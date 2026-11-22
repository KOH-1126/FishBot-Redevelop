#!/usr/bin/env bash
set -e
PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
export PYTHONPATH="$PROJECT_DIR/../../ros2_packages/m1c1_lidar${PYTHONPATH:+:$PYTHONPATH}"
exec /usr/bin/python3 -m m1c1_lidar.node "$@"
