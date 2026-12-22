#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

exec colcon --log-base "${RM_VISION_RUN_DIR}/artifacts/colcon-log" build \
  --symlink-install \
  --event-handlers console_cohesion+ \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Debug "$@"
