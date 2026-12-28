#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

# The configured firmware build supplies generated uORB declarations only.
# All control/reference code runs on the host, with no device or uORB runtime.
test_output_dir="${PALLETRONE_TEST_DIR:-/tmp/palletrone-manual-tests}"
mkdir -p "$test_output_dir"
test_build_dir="${PX4_TEST_HEADERS:-build/px4_fmu-v6c_default}"
flags=(-std=gnu++14 -O0 -g -D__PX4_POSIX -include src/include/visibility.h
       -I. -Iplatforms/posix/include -Iplatforms/common/include -Iplatforms/common
       -Isrc -Isrc/include -Isrc/lib -Isrc/lib/matrix -I"$test_build_dir")

g++ "${flags[@]}" -Wall -Wextra -Werror \
    validation/palletrone_manual_reference_test.cpp -o "$test_output_dir/reference_test"
"$test_output_dir/reference_test"

g++ "${flags[@]}" -Isrc/modules/mc_pos_control/Takeoff -Isrc/modules/mc_pos_control/PositionControl \
    src/modules/mc_pos_control/PositionControl/PositionControlTest.cpp \
    src/modules/mc_pos_control/PositionControl/ControlMathTest.cpp \
    src/modules/mc_pos_control/PositionControl/PositionControl.cpp \
    src/modules/mc_pos_control/PositionControl/ControlMath.cpp \
    src/modules/mc_pos_control/Takeoff/TakeoffTest.cpp \
    src/modules/mc_pos_control/Takeoff/Takeoff.cpp \
    src/lib/hysteresis/hysteresis.cpp \
    validation/palletrone_mode_test.cpp \
    src/modules/commander/ModeUtil/control_mode.cpp \
    -lgtest -lgtest_main -pthread -o "$test_output_dir/control_test"
"$test_output_dir/control_test"
