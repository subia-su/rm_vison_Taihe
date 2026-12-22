#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export RM_VISION_BUILD_TYPE=Debug

exec "${ROOT}/tools/run_logged.sh" --label build-debug -- \
  bash "${ROOT}/tools/build_debug_command.sh" "$@"
