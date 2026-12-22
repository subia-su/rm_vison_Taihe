#!/usr/bin/env bash
# rm_vision 开机自启动：自瞄管线 + 网页 YOLO 检测框可视化
# 由 systemd 服务 rm_vision.service 调用。
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

if [[ "${RM_VISION_RUN_WRAPPED:-0}" != "1" ]]; then
  exec "${SCRIPT_DIR}/run_logged.sh" --label auto-start -- "$0" "$@"
fi

LOG_DIR="${RM_VISION_RUN_DIR}/artifacts"
mkdir -p "$LOG_DIR"
VISUALIZER_PID=""
# systemd 部署不限制为本机回环，否则跨机话题可能收不到。
unset ROS_LOCALHOST_ONLY

log() { printf '[%s] %s\n' "$(date '+%F %T')" "$*" | tee -a "${LOG_DIR}/auto_start.log"; }

cleanup() {
  if [[ -n "${VISUALIZER_PID}" ]] && kill -0 "${VISUALIZER_PID}" 2>/dev/null; then
    kill -TERM "${VISUALIZER_PID}" 2>/dev/null || true
    wait "${VISUALIZER_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

stop_all() {
  pkill -f vision_bringup 2>/dev/null
  pkill -f armor_visualizer 2>/dev/null
  pkill -f _ros2_daemon 2>/dev/null
  sleep 2
}

start_bringup() {
  cd "$WORKSPACE_DIR"
  source /opt/ros/"${ROS_DISTRO:-humble}"/setup.bash
  source install/setup.bash
  # 注意：不设 ROS_LOCALHOST_ONLY（设了会导致话题数据收不到）
  ros2 launch rm_vision_bringup vision_bringup.launch.py \
    >> "${LOG_DIR}/vision_bringup.log" 2>&1
}

start_visualizer() {
  cd "$WORKSPACE_DIR"
  source /opt/ros/"${ROS_DISTRO:-humble}"/setup.bash
  source install/setup.bash
  while true; do
    printf '[%s] starting armor_visualizer\n' "$(date '+%F %T')" \
      >> "${LOG_DIR}/visualizer.log"
    python3 tools/armor_visualizer.py --mode web --port 8081 \
      >> "${LOG_DIR}/visualizer.log" 2>&1
    printf '[%s] visualizer exited, restarting in 3s\n' "$(date '+%F %T')" \
      >> "${LOG_DIR}/visualizer.log"
    sleep 3
  done
}

# ---- 主流程 ----
stop_all
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null

log "=== auto start begin ==="

start_bringup &
BRINGUP_PID=$!
log "vision_bringup pid=${BRINGUP_PID}"

# 等管线就绪（相机初始化 + 检测器加载 engine + 串口/跟踪器延时启动）
sleep 15

start_visualizer &
VISUALIZER_PID=$!
log "armor_visualizer pid=${VISUALIZER_PID}"

# 主进程跟随 bringup：bringup 异常退出则本脚本退出，
# systemd 按 Restart=on-failure 在 5s 后重启整个服务（含可视化）
wait $BRINGUP_PID
status=$?
log "vision_bringup exited with ${status}; systemd will restart on failure"
exit "${status}"
