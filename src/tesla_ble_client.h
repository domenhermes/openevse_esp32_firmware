#ifndef _TESLA_BLE_CLIENT_H
#define _TESLA_BLE_CLIENT_H

#if ENABLE_TESLA_BLE

#include <Arduino.h>
#include <NimBLEDevice.h>

#include <adapters.h>
#include <nvs.h>
#include <vehicle.h>

#include <deque>
#include <memory>
#include <string>
#include <vector>

// Tesla BLE vehicle data source -- library bring-up (plan slice 1).
//
// Host adapter for the yoziru/tesla-ble library: TeslaBLE::Vehicle drives the
// Tesla BLE protocol and needs the host to provide a BleAdapter (frame
// writes), a StorageAdapter (persisted private key / sessions, NVS here) and
// the BLE plumbing around it: connect, feed on_rx_data() with notifications,
// feed set_connected() with the link state, and call loop().
//
// TeslaBleClient wires that contract over NimBLE-Arduino and owns the GATT
// client lifecycle (async connect, service discovery, notification
// subscription, bounded TX chunk queue, reconnect). Nothing in the app
// constructs it yet -- wiring it into the vehicle_data_src selection is the
// next slice; this slice only proves the library compiles, links and fits.
//
// Not in this slice (later cards): pairing (key generation / whitelist send),
// vehicle polling policy, app config, status JSON.

// GATT interface the Tesla vehicle exposes (service + RX/TX characteristics).
#define TESLA_BLE_SERVICE_UUID "00000211-b2d1-43f0-9b88-960cebf8b91e"
#define TESLA_BLE_WRITE_UUID "00000212-b2d1-43f0-9b88-960cebf8b91e"
#define TESLA_BLE_READ_UUID "00000213-b2d1-43f0-9b88-960cebf8b91e"

// Persistence layer for the TeslaBLE library: blob storage in the "tesla_ble"
// NVS namespace, which already scopes our keys -- the only indirection is
// renaming the one library key longer than NVS's 15-char key cap
// ("session_infotainment", 20 chars).
class TeslaBleNvsStorage : public TeslaBLE::StorageAdapter
{
  public:
    bool begin();

    bool load(const std::string &key, std::vector<uint8_t> &buffer) override;
    bool save(const std::string &key, const std::vector<uint8_t> &buffer) override;
    bool remove(const std::string &key) override;

  private:
    const char *map_key(const std::string &key) const;

    nvs_handle_t handle_ = 0;
};

// Frame transport for the TeslaBLE library: hands whole frames over to
// TeslaBleClient::write_frame() for chunking onto the GATT write
// characteristic.
class TeslaBleBleAdapter : public TeslaBLE::BleAdapter
{
  public:
    explicit TeslaBleBleAdapter(class TeslaBleClient *client) : client_(client) {}

    bool write(const std::vector<uint8_t> &data) override;

  private:
    class TeslaBleClient *client_;
};

class TeslaBleClient : public NimBLEClientCallbacks
{
  public:
    TeslaBleClient() = default;

    // Initialises NimBLE, storage and the Vehicle (which loads the persisted
    // key/sessions), then starts an async connect to the vehicle. Call from
    // setup(); pump loop() from the main loop afterwards.
    //
    // `address` is the vehicle's MAC; `addr_type` 0 = public, 1 = random
    // (Tesla vehicles use random addresses -- the discovery step that finds
    // the MAC knows the type). No pairing here: the key whitelist step is a
    // later slice; until the car knows our key, polls return nothing useful.
    bool begin(const char *address, const char *vin, uint8_t addr_type = 1);

    // Pumps one TX chunk, the connection state machine and the library state
    // machine. Call every loop() iteration.
    void loop();

    TeslaBLE::Vehicle &vehicle() { return *vehicle_; }
    bool is_connected() const { return established_; }

  private:
    friend class TeslaBleBleAdapter;

    bool write_frame(const std::vector<uint8_t> &data);
    void connected_setup();
    void connection_lost();
    void schedule_reconnect();
    void drain_tx_queue();

    // NimBLEClientCallbacks
    void onConnect(NimBLEClient *client) override;
    void onConnectFail(NimBLEClient *client, int reason) override;
    void onDisconnect(NimBLEClient *client, int reason) override;

    // A maximum-size protocol frame (2048 B payload + framing) is ~114 chunks
    // of this size, so the backlog holds a couple of frames; the backlog
    // is bounded so a sick link cannot accumulate frames without limit (the
    // ESPHome component uses the same numbers).
    static constexpr size_t TX_CHUNK_LENGTH = 18;
    static constexpr size_t TX_MAX_CHUNKS = 256;
    static constexpr uint32_t RECONNECT_DELAY_MS = 5000;

    std::shared_ptr<TeslaBleNvsStorage> storage_;
    std::shared_ptr<TeslaBleBleAdapter> ble_adapter_;
    std::shared_ptr<TeslaBLE::Vehicle> vehicle_;

    NimBLEClient *nimble_client_ = nullptr;
    NimBLERemoteCharacteristic *write_char_ = nullptr;
    NimBLERemoteCharacteristic *read_char_ = nullptr;

    std::deque<std::vector<uint8_t>> tx_chunks_;

    NimBLEAddress peer_address_;
    bool link_connected_ = false;
    bool established_ = false;
    uint32_t reconnect_at_ = 0;
};

#endif // ENABLE_TESLA_BLE

#endif // _TESLA_BLE_CLIENT_H
