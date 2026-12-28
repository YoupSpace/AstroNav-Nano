#!/usr/bin/env bash
# Runs the real flight firmware (src/: setup() and loop()) on this computer against simulated
# sensors and checks the safety rules. Needs only g++ (C++17). Exit code 0 = all passed.
#   test/host_sim/run.sh              all scenarios (+ every CSV in test/host_sim/logs/)
#   test/host_sim/run.sh throw -v     one scenario with the firmware's serial output
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
BUILD="$HERE/build"
SRC="${ASTRONAV_SRC:-$ROOT/src}"   # override to test another firmware tree
rm -rf "$BUILD" && mkdir -p "$BUILD/src"
cp "$SRC"/*.h "$SRC"/*.cpp "$BUILD/src/"
# Hardware-only parts are replaced by the simulator (sim.cpp): OTP, flash ID, IMU/SPI setup.
rm -f "$BUILD/src/otp_memory.cpp" "$BUILD/src/flash_identity.cpp"
sed -i 's/^static bool readImuFrameAttempt(/static bool readImuFrameAttempt_real(/;
        s/^bool configureImu() {/bool configureImu_real() {/;
        s/^bool verifyImuStream() {/bool verifyImuStream_real() {/;
        s/^bool configureGyroUiLowPass() {/bool configureGyroUiLowPass_real() {/' "$BUILD/src/hardware_control.cpp"
sed -i '0,/^#include <cmath>/s//#include <cmath>\nbool readImuFrameAttempt(float \&ax, float \&ay, float \&az, float \&gx, float \&gy, float \&gz);/' \
  "$BUILD/src/hardware_control.cpp"
for f in readImuFrameAttempt_real configureImu_real verifyImuStream_real configureGyroUiLowPass_real; do
  grep -q "$f" "$BUILD/src/hardware_control.cpp" || { echo "run.sh: could not replace $f in hardware_control.cpp" >&2; exit 2; }
done
g++ -std=gnu++17 -O1 -w -I"$HERE/fake" -I"$BUILD/src" -o "$BUILD/sim" "$BUILD"/src/*.cpp "$HERE/sim.cpp"

export SIM_DATA="$HERE/data"
if [ $# -gt 0 ]; then
  "$BUILD/sim" "$@"
  exit $?
fi

scenarios=(throw carry carry_flat carry_tilt hop flight vent relaunch pop pop_thump pop_flight)
shopt -s nullglob
for csv in "$HERE"/logs/*.csv; do scenarios+=("log:$csv"); done
fail=0
for s in "${scenarios[@]}"; do
  line=$("$BUILD/sim" "$s" | grep '^RESULT') || true
  echo "${line/$HERE\//}"
  [[ "$line" == RESULT\ PASS* ]] || fail=1
done
if [ $fail -eq 0 ]; then echo "host_sim: all ${#scenarios[@]} scenarios passed"; else echo "host_sim: FAILED"; fi
exit $fail
