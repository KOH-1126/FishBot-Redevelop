#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f "$ROOT/.agent_ws/install/local_setup.bash" ]]; then
  echo "Build the Agent first: $ROOT/scripts/build_agent.sh" >&2
  exit 1
fi
source /opt/ros/humble/setup.bash
source "$ROOT/.agent_ws/install/local_setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
if [[ "$ROS_DOMAIN_ID" != 0 ]]; then
  echo "This firmware uses domain 0; change MICRO_ROS_DOMAIN_ID and reflash for domain $ROS_DOMAIN_ID." >&2
  exit 1
fi
PORT="${1:-${MICRO_ROS_AGENT_PORT:-8888}}"
if [[ $# -gt 1 || ! "$PORT" =~ ^[0-9]{1,5}$ ]]; then
  echo "Usage: $0 [UDP_PORT] (1024-65535; default 8888)" >&2
  exit 1
fi
PORT=$((10#$PORT))
if (( PORT < 1024 || PORT > 65535 )); then
  echo "UDP port must be between 1024 and 65535." >&2
  exit 1
fi
echo "Starting micro-ROS UDP4 Agent on port $PORT (domain $ROS_DOMAIN_ID)"
exec "$ROOT/.agent_ws/install/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent" \
  udp4 --port "$PORT" -v "${AGENT_VERBOSITY:-4}"
