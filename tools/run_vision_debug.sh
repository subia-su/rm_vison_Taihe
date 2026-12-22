#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec "${ROOT}/tools/run_logged.sh" --label vision-debug -- \
  ros2 launch rm_vision_bringup yolo26_cpu_bringup.launch.py "$@"
