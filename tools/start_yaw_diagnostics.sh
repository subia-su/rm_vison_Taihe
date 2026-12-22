#!/usr/bin/env bash
# One compiled entry point; never load obsolete experimental overlays.
set -euo pipefail
export RM_VISION_RUN_LABEL=yaw-diagnostics
exec "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/start_mpc_feedback.sh" "$@"
