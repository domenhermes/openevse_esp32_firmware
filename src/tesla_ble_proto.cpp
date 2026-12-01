// Nanopb-generated protobuf tables for the TeslaBLE library.
//
// The library compiles these translation units from generated/src in its own
// CMake (see scripts/tesla_ble_gen.py); PlatformIO's library build does not
// scan that directory, so pull each generated unit in here -- the nanopb
// pattern for pre-generated files. One TU keeps the descriptor symbols
// defined exactly once.

#if ENABLE_TESLA_BLE

#include "car_server.pb.c"
#include "common.pb.c"
#include "errors.pb.c"
#include "keys.pb.c"
#include "managed_charging.pb.c"
#include "signatures.pb.c"
#include "universal_message.pb.c"
#include "vcsec.pb.c"
#include "vehicle.pb.c"
#include "google/protobuf/timestamp.pb.c"

#endif // ENABLE_TESLA_BLE
