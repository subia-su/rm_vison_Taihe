#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
if [[ "${RM_VISION_RUN_WRAPPED:-0}" != "1" ]]; then
  exec "${SCRIPT_DIR}/run_logged.sh" --label build-tinympc-stage -- "$0" "$@"
fi

cd "$ROOT"
source tools/setup_local.sh

build_base=build/tinympc-stage
install_base=install/tinympc-stage

colcon --log-base "${RM_VISION_RUN_DIR}/artifacts/colcon-log-tinympc-stage" build \
  --packages-select rm_serial_driver \
  --build-base "${build_base}" \
  --install-base "${install_base}" \
  --symlink-install \
  --event-handlers console_direct+ \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Debug

ctest --test-dir "${build_base}/rm_serial_driver" --output-on-failure
