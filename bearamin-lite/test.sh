#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
TEST_BUILD="${TEST_BUILD_DIR:-$ROOT/_local/tests}"
mkdir -p "$TEST_BUILD"
"${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror -I"$ROOT/third_party/ArduinoJson/src" "$ROOT/tests/test_bearamin_lite_midi.cpp" -o "$TEST_BUILD/midi"
"$TEST_BUILD/midi"
"${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror -I"$ROOT/third_party/bearfield-core/include" "$ROOT/test/test_bearcv_firmware.cpp" -o "$TEST_BUILD/firmware"
"$TEST_BUILD/firmware"
"${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror "$ROOT/tests/test_bearcv_dac_boot_policy.cpp" -o "$TEST_BUILD/dac"
"$TEST_BUILD/dac"

for test in update update_wire commission; do
  "${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -I"$ROOT/third_party/ArduinoJson/src" "$ROOT/tests/test_lite_${test}.cpp" -o "$TEST_BUILD/lite_${test}"
  "$TEST_BUILD/lite_${test}"
done

for test in ble_codec ble_admission release_profile cv_priority cv_schedule dac_clock sensor_handoff sensor_recovery; do
  "${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror -pthread -fsanitize=address,undefined -I"$ROOT/third_party/ArduinoJson/src" "$ROOT/tests/test_lite_${test}.cpp" -o "$TEST_BUILD/lite_${test}"
  "$TEST_BUILD/lite_${test}"
done
