#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
test_output_dir="${PALLETRONE_TEST_DIR:-/tmp/palletrone-land-yaw-tests}"
test_build_dir="${PX4_TEST_HEADERS:-build/px4_fmu-v6c_default}"
task_source_root="${PALLETRONE_FLIGHT_TASK_SOURCE_ROOT:-.}"
mkdir -p "$test_output_dir"
flags=(-std=gnu++14 -O0 -g -ffunction-sections -fdata-sections -fno-access-control
       -D__PX4_POSIX -D__PX4_LINUX -DPRINTF_LOG '-DMODULE_NAME="land_yaw_test"'
       -include src/include/visibility.h -I. -Iplatforms/posix/include
       -Iplatforms/common/include -Iplatforms/common -Isrc -Isrc/include -Isrc/modules -Isrc/lib -Isrc/lib/matrix
       -Iplatforms/posix/src/px4/generic/generic/include -Iplatforms/posix/src/px4/common/include
       -Iboards/px4/sitl/src
       -Isrc/modules/flight_mode_manager -Isrc/lib/slew_rate
       -I"$test_build_dir" -I"$test_build_dir/src/lib" -I"$test_build_dir/src/modules/flight_mode_manager")
for task_dir in src/modules/flight_mode_manager/tasks/*/; do flags+=(-I"$task_dir"); done
sources=(validation/palletrone_land_yaw_test.cpp validation/palletrone_flight_task_test_support.cpp
         "$task_source_root/src/modules/flight_mode_manager/FlightModeManager.cpp"
         "$task_source_root/src/modules/flight_mode_manager/tasks/FlightTask/FlightTask.cpp"
         src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp
         src/modules/flight_mode_manager/tasks/Failsafe/FlightTaskFailsafe.cpp
         src/modules/flight_mode_manager/tasks/Utility/{Sticks,StickAccelerationXY,StickYaw}.cpp
         src/lib/motion_planning/{PositionSmoothing,VelocitySmoothing}.cpp
         src/lib/weather_vane/WeatherVane.cpp src/lib/avoidance/ObstacleAvoidance.cpp
         src/lib/geo/geo.cpp src/lib/hysteresis/hysteresis.cpp
         src/lib/bezier/BezierN.cpp
         platforms/common/uORB/SubscriptionInterval.cpp)
topics=(vehicle_local_position home_position vehicle_local_position_setpoint trajectory_setpoint
        vehicle_constraints landing_gear vehicle_status vehicle_control_mode vehicle_land_detected
        vehicle_attitude_setpoint vehicle_command parameter_update takeoff_status position_setpoint_triplet
        manual_control_setpoint failsafe_flags vehicle_trajectory_waypoint vehicle_trajectory_bezier position_controller_status)
for topic in "${topics[@]}"; do sources+=("$test_build_dir/msg/topics_sources/$topic.cpp"); done
g++ "${flags[@]}" "${sources[@]}" -Wl,--gc-sections -lgtest -lgtest_main -pthread -o "$test_output_dir/land_yaw_test"
"$test_output_dir/land_yaw_test" "$@"
