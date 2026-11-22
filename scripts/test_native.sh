#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd -- "$ROOT/ESP-firmware/MainProject"
BUILD_DIR="$(mktemp -d)"
trap 'rm -rf "$BUILD_DIR"' EXIT
CXX="${CXX:-g++}"
FLAGS=(-std=c++11 -Wall -Wextra -Werror)
INCLUDES=(-Iinclude -Ilib/Kinematics -Ilib/Odom -Ilib/PidController -Ilib/SpeedRamp -Ilib/WheelControl -Ilib/RosOdometry)
"$CXX" "${FLAGS[@]}" -Ilib/AgentDiscovery test/native/agent_discovery_test.cpp -o "$BUILD_DIR/agent_discovery"
ROS_HEADERS="${MICROROS_INCLUDE_DIR:-.pio/libdeps/fishbot/micro_ros_platformio/libmicroros/include}"
if [[ ! -f "$ROS_HEADERS/nav_msgs/msg/odometry.h" ]]; then
    echo "Build once in $ROOT/ESP-firmware/MainProject with pio run -e fishbot to generate ROS message headers, then retry." >&2
    exit 1
fi
"$CXX" "${FLAGS[@]}" "${INCLUDES[@]}" lib/PidController/PidController.cpp test/native/pid_test.cpp -o "$BUILD_DIR/pid"
"$CXX" "${FLAGS[@]}" "${INCLUDES[@]}" test/native/ramp_test.cpp -o "$BUILD_DIR/ramp"
"$CXX" "${FLAGS[@]}" "${INCLUDES[@]}" lib/Kinematics/Kinematics.cpp lib/Odom/Odom.cpp test/native/kinematics_odom_test.cpp -o "$BUILD_DIR/kinematics_odom"
"$CXX" "${FLAGS[@]}" "${INCLUDES[@]}" -Itest/native/fakes lib/WheelControl/WheelControl.cpp lib/PidController/PidController.cpp lib/Kinematics/Kinematics.cpp lib/Odom/Odom.cpp test/native/wheel_control_test.cpp -o "$BUILD_DIR/wheel_control"
"$CXX" "${FLAGS[@]}" "${INCLUDES[@]}" -I"$ROS_HEADERS" test/native/ros_odometry_test.cpp -o "$BUILD_DIR/ros_odometry"
for name in agent_discovery pid ramp kinematics_odom wheel_control ros_odometry; do
    "$BUILD_DIR/$name"
    echo "$name: passed"
done
