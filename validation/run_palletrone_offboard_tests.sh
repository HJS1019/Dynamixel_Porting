#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
test_output_dir="${PALLETRONE_TEST_DIR:-/tmp/palletrone-offboard-tests}"
mkdir -p "$test_output_dir"
test_build_dir="${PX4_TEST_HEADERS:-build/px4_fmu-v6c_default}"
g++ -std=gnu++14 -O0 -g -D__PX4_POSIX -include src/include/visibility.h \
    -Iplatforms/posix/include -Iplatforms/common/include -Iplatforms/common \
    -Isrc -Isrc/include -Isrc/lib -Isrc/lib/matrix -I"$test_build_dir" \
    validation/palletrone_offboard_test.cpp \
    src/modules/mc_pos_control/PositionControl/PositionControl.cpp \
    src/modules/mc_pos_control/PositionControl/ControlMath.cpp \
    src/modules/mc_pos_control/Takeoff/Takeoff.cpp src/lib/hysteresis/hysteresis.cpp \
    src/modules/commander/ModeUtil/control_mode.cpp \
    -lgtest -lgtest_main -pthread -o "$test_output_dir/offboard_test"
"$test_output_dir/offboard_test"

# Execute the real Commander failsafe and its existing regression suite with
# a host-only parameter adapter; no uORB runtime or vehicle connection.
g++ -std=gnu++14 -O0 -g -D__PX4_POSIX -DEMSCRIPTEN_BUILD -DPRINTF_LOG \
    '-DMODULE_NAME="offboard_test"' -include src/include/visibility.h \
    -Iplatforms/posix/include -Iplatforms/common/include -Iplatforms/common \
    -Isrc -Isrc/include -Isrc/lib -Isrc/lib/matrix \
    -I"$test_build_dir" -I"$test_build_dir/src/lib" \
    validation/palletrone_offboard_failsafe_test.cpp \
    src/modules/commander/failsafe/failsafe_test.cpp \
    src/modules/commander/failsafe/failsafe.cpp src/modules/commander/failsafe/framework.cpp \
    -lgtest -lgtest_main -pthread -o "$test_output_dir/failsafe_test"
"$test_output_dir/failsafe_test"
"${PYTHON:-/usr/bin/python3}" validation/palletrone_dds_test.py
