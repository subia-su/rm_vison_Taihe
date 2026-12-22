#!/usr/bin/env bash
# Paired candidate: requires both STM32 targets with trajectory_reference.h.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ "${RM_VISION_RUN_WRAPPED:-0}" != "1" ]]; then
  exec "$root/tools/run_logged.sh" --label servo-reference -- "$0" "$@"
fi
if pgrep -u "$(id -u)" -x rm_serial_drive >/dev/null; then
  echo "Existing aim/serial process is running. Stop that launch first." >&2
  exit 2
fi
set +u
source /opt/ros/humble/setup.bash
source "$root/install/setup.bash"
set -u
cd "$root"
echo "Requires paired MCU firmware. Requesting reference progression, held tracked-armor LOS; keep S until direction is verified."
exec ros2 launch rm_vision_bringup yolo26_cpu_bringup.launch.py \
  aim_reference_mode:=line_of_sight mpc_frame_diagnostics:=true \
  los_hold_tracked_armor:=true mpc_reference_progression:=true "$@"
