#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_LOCALHOST_ONLY=0
echo "Press i/, to drive, j/l to rotate, u/o/m/. for arcs; k/K or Space stops; Ctrl-C exits."
echo "Default: 0.15 m/s, 0.8 rad/s. Commands are sent on key events only."
echo "The car holds the last command for up to 5 s; k/K sends zero immediately."
exec ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p speed:=0.15 -p turn:=0.8 -p stamped:=false -r cmd_vel:=/cmd_vel "$@"
