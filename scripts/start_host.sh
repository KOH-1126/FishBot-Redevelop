#!/usr/bin/env bash
# 一键启动上位机；可从任意目录执行，不需要手动 source ROS 环境。
set -eo pipefail
set +m  # 子进程由 setsid 单独分组，退出时只关闭本脚本启动的进程。

# ===================== 用户配置区 =====================
# 注释掉某一行即可不启动该组件；取消注释即可恢复。默认全部启动。
COMPONENTS=(
  agent       # 1. micro-ROS Agent（复用 run_agent.sh）
  lidar       # 2. 雷达 UDP 接收与 /scan 发布
  odom        # 3. 主控融合 /odom -> TF
  rviz        # 4. RViz + 模型/关节状态发布（复用 display.launch.py）
  keyboard    # 5. 当前终端键盘控制（复用 run_keyboard.sh）
)

AGENT_PORT="${MICRO_ROS_AGENT_PORT:-8888}"
LIDAR_PORT=8889
LIDAR_IP=""              # 留空自动发现；广播受限时填写雷达 IP。
LIDAR_ARGS=()            # 额外 ROS 参数，例如：(-p frame_id:=laser_link)
ODOM_ARGS=()             # 例如：(odom_topic:=/odom)
RVIZ_ARGS=(gui:=false)  # 沿用既有 overall.rviz 布局。
# =================== 用户配置区结束 ===================

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
MODE=run
WITH_SLAM=false
WITH_NAV=false
NAV_MAP="$ROOT/maps/metis/fishbot_map.yaml"
NAV_RVIZ="$ROOT/ros2_packages/fishbot_navigation/rviz/navigation.rviz"
SKIP=()
usage() {
  cat <<'EOF'
用法：./scripts/start_host.sh [选项]
  --slam             启动实车异步建图，RViz 使用地图视图
  --nav              使用已保存地图启动 AMCL 和 Nav2，自动关闭键盘控制
  --map 路径         为 --nav 指定地图 YAML，默认 maps/metis/fishbot_map.yaml
  --without 组件    本次跳过组件，可重复使用：agent/lidar/odom/rviz/keyboard/slam/nav
  --dry-run         只显示选中的启动命令，不启动程序
  --check           检查 ROS 环境、功能包、Agent 和端口，不启动程序
  -h, --help        显示帮助

长期选择：编辑脚本顶部 COMPONENTS，注释相应行即可禁用组件。
临时选择：./scripts/start_host.sh --without rviz --without keyboard
正常启动后，键盘控制使用当前终端；Ctrl-C 统一退出。
其他组件日志保存在 MyProject/data/local/host/每次启动的时间目录/。
EOF
}
die() { echo "错误：$*" >&2; exit 1; }
valid_component() {
  case "$1" in agent|lidar|odom|rviz|keyboard|slam|nav) return 0;; *) return 1;; esac
}
while (( $# )); do
  case "$1" in
    --slam) WITH_SLAM=true; shift ;;
    --nav) WITH_NAV=true; shift ;;
    --map)
      (( $# >= 2 )) && [[ -n "$2" && "$2" != --* ]] || die '--map 后需要地图 YAML 路径。'
      NAV_MAP="$(realpath -m -- "$2")"; shift 2 ;;
    --without)
      (( $# >= 2 )) || die '--without 后需要组件名。'
      valid_component "$2" || die "未知组件：$2"
      SKIP+=("$2"); shift 2 ;;
    --dry-run) MODE=preview; shift ;;
    --check) MODE=check; shift ;;
    -h|--help) usage; exit 0 ;;
    *) die "未知选项：$1（使用 --help 查看帮助）" ;;
  esac
done
if $WITH_SLAM; then COMPONENTS+=(slam); fi
if $WITH_NAV; then COMPONENTS+=(nav); fi
SELECTED=()
for component in "${COMPONENTS[@]}"; do
  valid_component "$component" || die "配置区有未知组件：$component"
  skip=false
  for item in "${SKIP[@]}" "${SELECTED[@]}"; do
    [[ "$component" != "$item" ]] || skip=true
  done
  if ! $skip; then SELECTED+=("$component"); fi
done
(( ${#SELECTED[@]} )) || die '未选择任何组件，请检查配置或 --without 选项。'
enabled() { [[ " ${SELECTED[*]} " == *" $1 "* ]]; }
if enabled nav; then
  if enabled slam; then die '--nav 和 --slam 不能同时运行，两者都发布 map 到 odom 的变换。'; fi
  NAV_COMPONENTS=()
  for component in "${SELECTED[@]}"; do
    if [[ "$component" != keyboard ]]; then NAV_COMPONENTS+=("$component"); fi
  done
  SELECTED=("${NAV_COMPONENTS[@]}")
fi
# 建图和导航需要 URDF 提供雷达 TF，关闭 RViz 时也发布机器人模型。
if ! enabled rviz && { enabled slam || enabled nav; }; then SELECTED+=(model); fi
command_for() {
  case "$1" in
    agent) CMD=("$ROOT/scripts/run_agent.sh" "$AGENT_PORT") ;;
    lidar)
      CMD=(ros2 run m1c1_lidar m1c1_lidar --ros-args -p "port:=$LIDAR_PORT")
      if [[ -n "$LIDAR_IP" ]]; then CMD+=(-p "device_ip:=$LIDAR_IP"); fi
      CMD+=("${LIDAR_ARGS[@]}") ;;
    odom) CMD=(ros2 launch fishbot_odometry odom_tf.launch.py "${ODOM_ARGS[@]}") ;;
    slam) CMD=(ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false
      "slam_params_file:=$ROOT/config/slam_toolbox.yaml") ;;
    nav) CMD=(ros2 launch fishbot_navigation navigation.launch.py "map:=$NAV_MAP") ;;
    rviz)
      CMD=(ros2 launch fishbot_description display.launch.py "${RVIZ_ARGS[@]}")
      if enabled slam; then CMD+=("rviz_config:=$ROOT/config/slam.rviz"); fi
      if enabled nav; then CMD+=("rviz_config:=$NAV_RVIZ"); fi
      ;;
    model) CMD=(ros2 launch fishbot_description display.launch.py gui:=false rviz:=false) ;;
    keyboard) CMD=("$ROOT/scripts/run_keyboard.sh") ;;
  esac
}
echo "选中组件：${SELECTED[*]}"
if [[ "$MODE" == preview ]]; then
  echo '将自动加载 /opt/ros/humble/setup.bash 和 MyProject/install/local_setup.bash'
  for component in "${SELECTED[@]}"; do
    command_for "$component"
    printf '[%s] ' "$component"; printf '%q ' "${CMD[@]}"; printf '\n'
  done
  exit 0
fi

[[ -f /opt/ros/humble/setup.bash ]] || die '未找到 ROS 2 Humble。'
source /opt/ros/humble/setup.bash
# local_setup 不引入构建时其他工作空间的 overlay。
if enabled lidar || enabled odom || enabled rviz || enabled model || enabled nav; then
  [[ -f "$ROOT/install/local_setup.bash" ]] || die \
    "请先在 $ROOT 执行：source /opt/ros/humble/setup.bash && colcon build --base-paths ros2_packages --symlink-install"
  source "$ROOT/install/local_setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_LOCALHOST_ONLY=0
export PYTHONUNBUFFERED=1

check_executable() {
  local prefix
  prefix="$(ros2 pkg prefix "$1" 2>/dev/null)" || die "缺少 ROS 功能包：$1，请先安装或构建。"
  [[ -x "$prefix/lib/$1/$2" ]] || die "缺少可执行程序：$1/$2"
}
check_port() {
  local port="$1" label="$2" listeners
  [[ "$port" =~ ^[0-9]{1,5}$ ]] || die "$label 端口必须为 1024–65535。"
  port=$((10#$port))
  (( port >= 1024 && port <= 65535 )) || die "$label 端口必须为 1024–65535。"
  if command -v ss >/dev/null 2>&1; then
    listeners="$(ss -H -lunp "sport = :$port")"
    [[ -z "$listeners" ]] || die "$label UDP $port 已被占用。已有组件可用 --without 跳过：
$listeners"
  fi
}
if enabled agent; then
  [[ "$ROS_DOMAIN_ID" == 0 ]] || die '当前主控固件使用 ROS_DOMAIN_ID=0。'
  agent_ws="${AGENT_WS:-$ROOT/.agent_ws}"
  if [[ -z "${AGENT_WS:-}" && ! -f "$agent_ws/install/local_setup.bash" ]]; then
    for candidate in "$ROOT/ESP-firmware/MainProject/.agent_ws" \
                     "$ROOT/ESP-firmware/Experiment-microros/.agent_ws"; do
      if [[ -f "$candidate/install/local_setup.bash" ]]; then agent_ws="$candidate"; break; fi
    done
  fi
  [[ -f "$agent_ws/install/local_setup.bash" && \
     -x "$agent_ws/install/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent" ]] || \
    die "请先构建 Agent：$ROOT/scripts/build_agent.sh"
  [[ -x "$ROOT/scripts/run_agent.sh" ]] || die '缺少 scripts/run_agent.sh 或执行权限。'
  check_port "$AGENT_PORT" Agent
  if [[ "${AGENT_DISCOVERY:-1}" == 1 ]]; then
    [[ -f "$ROOT/scripts/agent_discovery.py" ]] || die '缺少 scripts/agent_discovery.py。'
    check_port 8890 'Agent 自动发现'
    (( 10#$AGENT_PORT != 8890 )) || die 'Agent 不能占用自动发现端口 UDP 8890。'
  fi
fi
if enabled lidar; then
  check_executable m1c1_lidar m1c1_lidar
  check_port "$LIDAR_PORT" 雷达
  if enabled agent; then
    (( 10#$AGENT_PORT != 10#$LIDAR_PORT )) || die 'Agent 与雷达不能使用同一 UDP 端口。'
    if [[ "${AGENT_DISCOVERY:-1}" == 1 ]]; then
      (( 10#$LIDAR_PORT != 8890 )) || die '雷达不能占用 Agent 自动发现端口 UDP 8890。'
    fi
  fi
fi
if enabled odom; then check_executable fishbot_odometry odom_tf; fi
if enabled slam; then
  check_executable slam_toolbox async_slam_toolbox_node
  [[ -r "$ROOT/config/slam_toolbox.yaml" ]] || die '缺少 config/slam_toolbox.yaml。'
fi
if enabled nav; then
  [[ -f "$NAV_MAP" && -r "$NAV_MAP" ]] || die "地图 YAML 不可读：$NAV_MAP"
  check_executable fishbot_navigation nav_velocity_guard
  check_executable nav2_map_server map_server
  check_executable nav2_amcl amcl
  check_executable nav2_planner planner_server
  check_executable nav2_controller controller_server
  check_executable nav2_bt_navigator bt_navigator
  check_executable nav2_behaviors behavior_server
  check_executable nav2_lifecycle_manager lifecycle_manager
  check_executable nav2_velocity_smoother velocity_smoother
  check_executable nav2_collision_monitor collision_monitor
  for plugin in nav2_smac_planner nav2_regulated_pure_pursuit_controller; do
    ros2 pkg prefix "$plugin" >/dev/null 2>&1 || die "缺少 ROS 功能包：$plugin"
  done
fi
if enabled rviz || enabled model; then
  ros2 pkg prefix fishbot_description >/dev/null 2>&1 || die '缺少 fishbot_description。'
  check_executable robot_state_publisher robot_state_publisher
  check_executable joint_state_publisher joint_state_publisher
fi
if enabled rviz; then
  check_executable rviz2 rviz2
  if enabled slam; then
    [[ -r "$ROOT/config/slam.rviz" ]] || die '缺少 config/slam.rviz。'
  fi
  if enabled nav; then
    [[ -r "$NAV_RVIZ" ]] || die "缺少导航 RViz 配置：$NAV_RVIZ"
    ros2 pkg prefix nav2_rviz_plugins >/dev/null 2>&1 || die '缺少 nav2_rviz_plugins。'
  fi
fi
if enabled keyboard; then
  check_executable teleop_twist_keyboard teleop_twist_keyboard
  [[ -x "$ROOT/scripts/run_keyboard.sh" ]] || die '缺少 scripts/run_keyboard.sh 或执行权限。'
fi
for dependency in setsid env flock; do
  command -v "$dependency" >/dev/null || die "缺少系统命令：$dependency"
done
if [[ "$MODE" == check ]]; then
  echo '环境、所选功能包和 UDP 端口检查通过。'
  if enabled keyboard; then echo '实际启动键盘需在交互终端执行。'; fi
  if enabled rviz; then echo '启动 RViz 需有图形桌面环境。'; fi
  exit 0
fi
if enabled keyboard; then [[ -t 0 ]] || die '键盘控制需要交互终端，或使用 --without keyboard。'; fi
if enabled nav && enabled rviz; then
  echo '先用 RViz 的 2D Pose Estimate 设置实车位置和朝向，再发送 Nav2 Goal。'
elif enabled rviz; then
  [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]] || die 'RViz 需要图形桌面，或使用 --without rviz。'
fi

HOST_LOG_ROOT="$ROOT/data/local/host"
mkdir -p "$HOST_LOG_ROOT"
exec 9>"$HOST_LOG_ROOT/.start_host.lock"
flock -n 9 || die '本工程的启动脚本已在运行，请先在原终端按 Ctrl-C。'
LOG_DIR="$(mktemp -d "$HOST_LOG_ROOT/$(date +%Y-%m-%d_%H%M%S)-XXXXXX")"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$LOG_DIR/ros}"
echo "后台日志：$LOG_DIR"
echo 'Ctrl-C 关闭本次启动的全部组件。'
if enabled rviz; then
  if enabled slam; then
    echo 'RViz 使用 map 坐标系，收到有效扫描和 TF 后显示 /map。'
  elif enabled odom; then
    echo '沿用现有 RViz 布局；查看实车运动时，将 Fixed Frame 设为 odom。'
  fi
fi
PIDS=()
NAMES=()
TTY_STATE=""
exec 3<&0
if enabled keyboard; then TTY_STATE="$(stty -g <&3)"; fi
cleanup() {
  trap '' INT TERM HUP
  echo
  echo '正在关闭本次启动的组件…'
  local pid round alive index nav_pid=""
  for index in "${!NAMES[@]}"; do
    if [[ "${NAMES[$index]}" == nav ]]; then
      # 先关闭导航，让速度守护节点在 Agent 仍在线时发送停车指令。
      nav_pid="${PIDS[$index]}"
      if kill -INT "$nav_pid" 2>/dev/null; then sleep 0.35; fi
    fi
  done
  for pid in "${PIDS[@]}"; do
    if [[ "$pid" != "$nav_pid" ]]; then kill -INT -- "-$pid" 2>/dev/null || true; fi
  done
  # 给 ROS launch 时间关闭其节点，再处理未响应的整个进程组。
  for ((round=0; round<50; round++)); do
    alive=false
    for pid in "${PIDS[@]}"; do
      if kill -0 -- "-$pid" 2>/dev/null; then alive=true; fi
    done
    if ! $alive; then break; fi
    sleep 0.1
  done
  for pid in "${PIDS[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  sleep 0.5
  for pid in "${PIDS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done
  for pid in "${PIDS[@]}"; do wait "$pid" 2>/dev/null || true; done
  if [[ -n "$TTY_STATE" ]]; then stty "$TTY_STATE" <&3 || true; fi
  echo "已退出。后台日志：$LOG_DIR"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP
start_component() {
  local component="$1"
  command_for "$component"
  echo "启动 $component"
  # 异步任务默认忽略 SIGINT；重置信号后 ROS 节点才能正常处理 Ctrl-C。
  # 关闭子进程中的锁 FD，避免异常退出后锁被其后代持有。
  if [[ "$component" == keyboard ]]; then
    env --default-signal=INT,QUIT setsid "${CMD[@]}" <&3 3<&- 9>&- &
  else
    env --default-signal=INT,QUIT setsid "${CMD[@]}" \
      </dev/null 3<&- 9>&- >"$LOG_DIR/$component.log" 2>&1 &
  fi
  PIDS+=("$!")
  NAMES+=("$component")
}
# 键盘最后启动，防止其他组件的启动提示挤占键盘帮助。
for component in "${SELECTED[@]}"; do
  if [[ "$component" != keyboard ]]; then start_component "$component"; fi
done
if enabled keyboard; then start_component keyboard; fi

# 任一组件退出即统一收尾，避免只剩部分组件运行却没有提示。
status=0
while :; do
  for pid in "${PIDS[@]}"; do
    if ! kill -0 "$pid" 2>/dev/null; then
      finished="$pid"
      wait "$pid" || status=$?
      break 2
    fi
  done
  sleep 0.2
done
for index in "${!PIDS[@]}"; do
  if [[ "${PIDS[$index]}" == "$finished" ]]; then
    component="${NAMES[$index]}"
    echo "组件 $component 已退出（状态 $status）。"
    if [[ "$component" != keyboard ]]; then
      echo "最近日志：$LOG_DIR/$component.log"
      tail -n 20 "$LOG_DIR/$component.log"
      # 后台常驻组件即使以 0 提前退出，也不视为整套启动成功。
      if (( status == 0 )); then status=1; fi
    fi
    break
  fi
done
exit "$status"
