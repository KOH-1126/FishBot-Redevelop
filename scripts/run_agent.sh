#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
# Prefer the project-level Agent, while allowing existing firmware-local installs.
if [[ -z "${AGENT_WS:-}" ]]; then
  AGENT_WS="$ROOT/.agent_ws"
  for EXISTING in "$ROOT/ESP-firmware/MainProject/.agent_ws" \
                  "$ROOT/ESP-firmware/Experiment-microros/.agent_ws"; do
    if [[ ! -f "$AGENT_WS/install/local_setup.bash" && -f "$EXISTING/install/local_setup.bash" ]]; then
      AGENT_WS="$EXISTING"
      break
    fi
  done
fi
if [[ ! -f "$AGENT_WS/install/local_setup.bash" ]]; then
  echo "Build the Agent first: $ROOT/scripts/build_agent.sh" >&2
  exit 1
fi
source /opt/ros/humble/setup.bash
source "$AGENT_WS/install/local_setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_LOCALHOST_ONLY=0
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
# 只报告冲突，不自动终止已有进程；同一端口只运行一个 Agent。
if command -v ss >/dev/null 2>&1; then
  LISTENERS="$(ss -H -lunp "sport = :$PORT")"
  if [[ -n "$LISTENERS" ]]; then
    echo "UDP 端口 $PORT 已被占用，无法重复启动 Agent：" >&2
    echo "$LISTENERS" >&2
    echo "如果已有 Agent 正在运行，直接使用即可；需要重启时，先在原终端按 Ctrl-C。" >&2
    exit 1
  fi
fi
echo "Starting micro-ROS UDP4 Agent on port $PORT (domain $ROS_DOMAIN_ID)"
AGENT_COMMAND=("$AGENT_WS/install/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent"
  udp4 --port "$PORT" -v "${AGENT_VERBOSITY:-4}")
case "${AGENT_DISCOVERY:-1}" in
  1) exec /usr/bin/python3 "$ROOT/scripts/agent_discovery.py" --port "$PORT" \
       --domain "$ROS_DOMAIN_ID" -- "${AGENT_COMMAND[@]}" ;;
  0) exec "${AGENT_COMMAND[@]}" ;;
  *) echo 'AGENT_DISCOVERY must be 0 or 1.' >&2; exit 1 ;;
esac
