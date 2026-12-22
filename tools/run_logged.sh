#!/usr/bin/env bash
# Run one project command inside an isolated, timestamped log directory.
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LABEL="command"
LOG_ROOT="${RM_VISION_LOG_ROOT:-${ROOT}/logs}"
LOAD_ENV=1

usage() {
  printf 'usage: %s [--label NAME] [--log-root DIR] [--no-setup] -- COMMAND [ARGS...]\n' \
    "$(basename "$0")"
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --label)
      LABEL="${2:?missing label}"
      shift 2
      ;;
    --log-root)
      LOG_ROOT="${2:?missing log root}"
      shift 2
      ;;
    --no-setup)
      LOAD_ENV=0
      shift
      ;;
    --)
      shift
      break
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      break
      ;;
  esac
done

if [[ $# -eq 0 ]]; then
  usage >&2
  exit 2
fi

COMMAND=("$@")
safe_label="${LABEL//[^A-Za-z0-9_.-]/_}"
safe_label="${safe_label:-command}"
run_id="$(date '+%Y%m%d_%H%M%S_%N')_${safe_label}_$$"
runs_root="${LOG_ROOT}/runs"
archive_root="${LOG_ROOT}/archives"
run_dir="${runs_root}/${run_id}"
archive_path="${archive_root}/${run_id}.tar.gz"
console_log="${run_dir}/console.log"

mkdir -p "${run_dir}/ros" "${run_dir}/ros_home" "${run_dir}/artifacts" "${archive_root}"

export RM_VISION_RUN_DIR="${run_dir}"
export RM_VISION_RUN_WRAPPED=1
export RM_VISION_BUILD_TYPE="${RM_VISION_BUILD_TYPE:-Debug}"
export ROS_HOME="${run_dir}/ros_home"
export ROS_LOG_DIR="${run_dir}/ros"

printf '%q ' "${COMMAND[@]}" > "${run_dir}/command.txt"
printf '\n' >> "${run_dir}/command.txt"

started_at="$(date --iso-8601=seconds)"
started_ns="$(date +%s%N)"
{
  printf 'run_id=%s\n' "${run_id}"
  printf 'label=%s\n' "${safe_label}"
  printf 'started_at=%s\n' "${started_at}"
  printf 'working_directory=%s\n' "${PWD}"
  printf 'project_root=%s\n' "${ROOT}"
  printf 'user=%s\n' "${USER:-unknown}"
  printf 'host=%s\n' "$(hostname)"
  printf 'ros_distro=%s\n' "${ROS_DISTRO:-unset}"
  printf 'build_type=%s\n' "${RM_VISION_BUILD_TYPE}"
} > "${run_dir}/metadata.txt"

status=0
signalled=0
trap 'signalled=1' INT TERM

if [[ "${LOAD_ENV}" -eq 1 ]]; then
  # shellcheck source=tools/setup_local.sh
  set +u
  source "${ROOT}/tools/setup_local.sh" >> "${console_log}" 2>&1
  setup_status=$?
  set -u
  if [[ "${setup_status}" -ne 0 ]]; then
    printf 'Failed to load tools/setup_local.sh\n' >> "${console_log}"
    status=1
  fi
fi

if [[ "${status}" -eq 0 ]]; then
  "${COMMAND[@]}" 2>&1 | tee -a "${console_log}"
  status="${PIPESTATUS[0]}"
fi

if [[ "${signalled}" -eq 1 && "${status}" -eq 0 ]]; then
  status=130
fi

ended_at="$(date --iso-8601=seconds)"
ended_ns="$(date +%s%N)"
duration_ms="$(( (ended_ns - started_ns) / 1000000 ))"

printf '{"run_id":"%s","label":"%s","exit_code":%d,"started_at":"%s","ended_at":"%s","duration_ms":%d,"console_log":"console.log","archive":"%s"}\n' \
  "${run_id}" "${safe_label}" "${status}" "${started_at}" "${ended_at}" \
  "${duration_ms}" "$(basename "${archive_path}")" > "${run_dir}/result.json"

printf 'Run directory: %s\n' "${run_dir}" | tee -a "${console_log}"
printf 'Exit code: %s\n' "${status}" | tee -a "${console_log}"

if tar -czf "${archive_path}" -C "${runs_root}" "${run_id}"; then
  ln -sfn "${run_dir}" "${LOG_ROOT}/latest-run"
  ln -sfn "${archive_path}" "${LOG_ROOT}/latest-archive.tar.gz"
  printf 'Archived logs: %s\n' "${archive_path}" | tee -a "${console_log}"
else
  printf 'Failed to archive logs: %s\n' "${archive_path}" | tee -a "${console_log}"
  if [[ "${status}" -eq 0 ]]; then
    status=1
  fi
fi

exit "${status}"
