#include "tesla_ble_client.h"

#if ENABLE_TESLA_BLE

#include "debug.h"

#include <algorithm>
#include <cstdio>

// ---------------------------------------------------------------------------
// Library log bridge. The library's default ESP_PLATFORM path writes via
// esp_log, which lands on UART0 -- the RAPI port on this board. Route it to
// the debug stream instead.
// ---------------------------------------------------------------------------

static void tesla_ble_log_cb(TeslaBLE::LogLevel level, const char *tag, int line,
                             const char *format, va_list args)
{
  (void)tag;
  (void)line;

  // Note: do not name TeslaBLE::LogLevel::DEBUG here -- MicroDebug.h defines
  // a DEBUG macro that would rewrite the token. Compare by level value
  // instead (defs.h: 0 ERROR, 1 WARN, 2 INFO, 3 DEBUG, 4 VERBOSE).
#ifndef ENABLE_DEBUG
  if (level >= TeslaBLE::LogLevel(3)) {
    return;
  }
#endif

  char buf[256];
  if (vsnprintf(buf, sizeof(buf), format, args) <= 0) {
    return;
  }
  DEBUG_PORT.printf("[TeslaBLE] %s\n", buf);
}

// ---------------------------------------------------------------------------
// TeslaBleNvsStorage
// ---------------------------------------------------------------------------

bool TeslaBleNvsStorage::begin()
{
  // nvs_flash_init() already ran in the Arduino core startup; opening the
  // namespace is all that is left. A failure degrades to no persistence --
  // the library re-authenticates each connection without saved sessions.
  nvs_handle_t handle;
  if (nvs_open("tesla_ble", NVS_READWRITE, &handle) != ESP_OK) {
    return false;
  }
  handle_ = handle;
  return true;
}

// Only "session_infotainment" (20 chars) exceeds NVS's 15-char key cap; the
// other library keys are used as-is. The shortened name must stay stable
// because NVS data outlives firmware upgrades.
const char *TeslaBleNvsStorage::map_key(const std::string &key) const
{
  if (key == "session_infotainment") {
    return "infotainment";
  }
  return key.c_str();
}

bool TeslaBleNvsStorage::load(const std::string &key, std::vector<uint8_t> &buffer)
{
  if (!handle_) {
    return false;
  }

  size_t size = 0;
  if (nvs_get_blob(handle_, map_key(key), nullptr, &size) != ESP_OK || size == 0) {
    return false;
  }
  buffer.resize(size);
  return nvs_get_blob(handle_, map_key(key), buffer.data(), &size) == ESP_OK;
}

bool TeslaBleNvsStorage::save(const std::string &key, const std::vector<uint8_t> &buffer)
{
  if (!handle_) {
    return false;
  }

  if (nvs_set_blob(handle_, map_key(key), buffer.data(), buffer.size()) != ESP_OK) {
    return false;
  }
  return nvs_commit(handle_) == ESP_OK;
}

bool TeslaBleNvsStorage::remove(const std::string &key)
{
  if (!handle_) {
    return false;
  }

  if (nvs_erase_key(handle_, map_key(key)) != ESP_OK) {
    return false;
  }
  return nvs_commit(handle_) == ESP_OK;
}

// ---------------------------------------------------------------------------
// TeslaBleBleAdapter
// ---------------------------------------------------------------------------

bool TeslaBleBleAdapter::write(const std::vector<uint8_t> &data)
{
  return client_ && client_->write_frame(data);
}

// ---------------------------------------------------------------------------
// TeslaBleClient
// ---------------------------------------------------------------------------

bool TeslaBleClient::begin(const char *address, const char *vin, uint8_t addr_type)
{
  if (!NimBLEDevice::isInitialized()) {
    NimBLEDevice::init("OpenEVSE");
  }

  TeslaBLE::set_log_callback(tesla_ble_log_cb);

  storage_ = std::make_shared<TeslaBleNvsStorage>();
  if (!storage_->begin()) {
    // Keep going without persistence: sessions then live for one connection.
    DEBUG_PORT.printf("[TeslaBLE] NVS unavailable, continuing without persistence\n");
  }

  ble_adapter_ = std::make_shared<TeslaBleBleAdapter>(this);
  // The Vehicle constructor loads the private key and both domain sessions
  // from the storage adapter, so it must come after it is initialized.
  vehicle_ = std::make_shared<TeslaBLE::Vehicle>(ble_adapter_, storage_);
  vehicle_->set_vin(vin);

  nimble_client_ = NimBLEDevice::createClient();
  if (!nimble_client_) {
    return false;
  }
  nimble_client_->setClientCallbacks(this, false);
  peer_address_ = NimBLEAddress(address, addr_type);

  reconnect_at_ = millis();
  return true;
}

bool TeslaBleClient::write_frame(const std::vector<uint8_t> &data)
{
  // Whole-frame admission: only queue complete frames, so a rejected write
  // never leaves half a frame in flight. A false return surfaces to the
  // library as a failed attempt and it retries the frame.
  const size_t chunks = (data.size() + TX_CHUNK_LENGTH - 1) / TX_CHUNK_LENGTH;
  if (!is_connected() || tx_chunks_.size() + chunks > TX_MAX_CHUNKS) {
    return false;
  }

  for (size_t i = 0; i < data.size(); i += TX_CHUNK_LENGTH) {
    size_t len = std::min(TX_CHUNK_LENGTH, data.size() - i);
    tx_chunks_.emplace_back(data.begin() + i, data.begin() + i + len);
  }
  return true;
}

void TeslaBleClient::schedule_reconnect()
{
  reconnect_at_ = millis() + RECONNECT_DELAY_MS;
}

void TeslaBleClient::connection_lost()
{
  write_char_ = nullptr;
  read_char_ = nullptr;
  tx_chunks_.clear();
  if (established_) {
    established_ = false;
    // Resets peer sessions and pending requests for the next connection.
    vehicle_->set_connected(false);
  }
  schedule_reconnect();
}

void TeslaBleClient::connected_setup()
{
  auto *service = nimble_client_->getService(NimBLEUUID(TESLA_BLE_SERVICE_UUID));
  if (!service) {
    DEBUG_PORT.printf("[TeslaBLE] vehicle service not found, retrying\n");
    nimble_client_->disconnect();
    return;
  }

  write_char_ = service->getCharacteristic(NimBLEUUID(TESLA_BLE_WRITE_UUID));
  read_char_ = service->getCharacteristic(NimBLEUUID(TESLA_BLE_READ_UUID));
  if (!write_char_ || !read_char_) {
    DEBUG_PORT.printf("[TeslaBLE] vehicle characteristics not found, retrying\n");
    nimble_client_->disconnect();
    return;
  }

  if (!read_char_->subscribe(true, [this](NimBLERemoteCharacteristic *, uint8_t *data, size_t length, bool) {
        vehicle_->on_rx_data(std::vector<uint8_t>(data, data + length));
      })) {
    DEBUG_PORT.printf("[TeslaBLE] notify subscription failed, retrying\n");
    nimble_client_->disconnect();
    return;
  }

  established_ = true;
  vehicle_->set_connected(true);
  DEBUG_PORT.printf("[TeslaBLE] connected to vehicle\n");
}

void TeslaBleClient::drain_tx_queue()
{
  if (tx_chunks_.empty() || !write_char_) {
    return;
  }
  auto &chunk = tx_chunks_.front();
  // write without response: the Tesla characteristic does not ack writes.
  // One chunk per loop() iteration, like the ESPHome reference adapter -- a
  // failed write stays queued and is retried on the next loop() iteration
  // (no backoff/drop policy yet; lands with the wiring slice).
  if (write_char_->writeValue(chunk.data(), chunk.size(), false)) {
    tx_chunks_.pop_front();
  }
}

void TeslaBleClient::loop()
{
  if (!nimble_client_ || !vehicle_) {
    return;
  }

  if (!link_connected_) {
    if ((long)(millis() - reconnect_at_) >= 0) {
      reconnect_at_ = millis() + RECONNECT_DELAY_MS;
      // deleteAttributes clears the stale service/characteristic objects from
      // the previous connection.
      nimble_client_->connect(peer_address_, true, true, true);
    }
    vehicle_->loop();
    return;
  }

  if (!established_) {
    connected_setup();
    if (!established_) {
      vehicle_->loop();
      return;
    }
  }

  drain_tx_queue();
  vehicle_->loop();
}

void TeslaBleClient::onConnect(NimBLEClient *client)
{
  (void)client;
  link_connected_ = true;
}

void TeslaBleClient::onConnectFail(NimBLEClient *client, int reason)
{
  (void)client;
  DEBUG_PORT.printf("[TeslaBLE] connect failed, reason %d\n", reason);
  link_connected_ = false;
  schedule_reconnect();
}

void TeslaBleClient::onDisconnect(NimBLEClient *client, int reason)
{
  (void)client;
  DEBUG_PORT.printf("[TeslaBLE] disconnected, reason %d\n", reason);
  link_connected_ = false;
  connection_lost();
}

#endif // ENABLE_TESLA_BLE
