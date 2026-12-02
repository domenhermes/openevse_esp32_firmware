"""Add the TeslaBLE library's generated protobuf dirs to the build.

yoziru/tesla-ble ships its nanopb-generated files in generated/include and
generated/src and only wires them up in its own CMake (used by the ESP-IDF /
ESPHome consumers). PlatformIO's library build sees only srcDir/includeDir, so
its own sources fail on `#include "vehicle.pb.h"`. Appending the generated
dirs to the project CPPPATH here reaches the library's translation units too,
the same way the [env] -Wno-* flags do.
"""

Import("env")
import os

libdeps = env["PROJECT_LIBDEPS_DIR"]
tesla_gen = os.path.join(libdeps, env["PIOENV"], "TeslaBLE", "generated")
# Envs that do not depend on tesla-ble (4MB, simulator) have no TeslaBLE in
# their libdeps: no generated dirs, no per-build noise. pio run installs
# lib_deps before pre-scripts run, so a tesla-ble env always has the dir.
if os.path.isdir(tesla_gen):
    env.Append(CPPPATH=[os.path.join(tesla_gen, "include"), os.path.join(tesla_gen, "src")])
