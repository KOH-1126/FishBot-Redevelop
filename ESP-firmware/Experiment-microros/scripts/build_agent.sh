#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
mkdir -p "$ROOT/.agent_ws/src"
touch "$ROOT/.agent_ws/COLCON_IGNORE"
cd "$ROOT/.agent_ws"

checkout() {
  local name="$1" url="$2" revision="$3"
  if [[ ! -d "src/$name/.git" ]]; then
    git clone --no-checkout "$url" "src/$name"
    git -C "src/$name" checkout --detach "$revision"
  fi
  if [[ "$(git -C "src/$name" rev-parse HEAD)" != "$revision" ]]; then
    echo "Unexpected revision in src/$name; expected $revision" >&2
    exit 1
  fi
}
checkout micro-ROS-Agent https://github.com/micro-ROS/micro-ROS-Agent.git c93ee764e0d2ef4907aeb29233c68cb5f4b56976
checkout micro_ros_msgs https://github.com/micro-ROS/micro_ros_msgs.git c9062eb3860d16c1bff1423923de3b0956fd4734
colcon build --base-paths src --parallel-workers 2 --cmake-args \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  -DUAGENT_USE_SYSTEM_LOGGER=ON -DPython3_EXECUTABLE=/usr/bin/python3
