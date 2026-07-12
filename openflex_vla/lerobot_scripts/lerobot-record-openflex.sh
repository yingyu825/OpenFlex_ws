#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OPENFLEX_VLA_SRC="$(cd "${SCRIPT_DIR}/.." && pwd)"
WORKSPACE_ROOT="$(cd "${OPENFLEX_VLA_SRC}/../.." && pwd)"

LEROBOT_PYTHON="${LEROBOT_PYTHON:-${HOME}/anaconda3/envs/lerobot/bin/python}"
LEROBOT_RECORD_SCRIPT="${SCRIPT_DIR}/lerobot_record_openflex.py"
LOG_FILE="${OPENFLEX_RECORD_LOG_FILE:-}"

if [[ ! -x "${LEROBOT_PYTHON}" ]]; then
    echo "LeRobot Python not found: ${LEROBOT_PYTHON}" >&2
    exit 1
fi

if [[ ! -f "${WORKSPACE_ROOT}/install/setup.bash" ]]; then
    echo "Workspace not built: ${WORKSPACE_ROOT}/install/setup.bash is missing" >&2
    exit 1
fi

set +u
source /opt/ros/humble/setup.bash
source "${WORKSPACE_ROOT}/install/setup.bash"
set -u

export PYTHONPATH="${OPENFLEX_VLA_SRC}/lerobot_robot_openflex_follower_ros2:${OPENFLEX_VLA_SRC}/lerobot_teleoperator_openflex_leader_ros2:${OPENFLEX_VLA_SRC}/openarmx_lerobot:${PYTHONPATH:-}"

if [[ -n "${LOG_FILE}" ]]; then
    mkdir -p "$(dirname "${LOG_FILE}")"
    echo "OpenFlex recorder log: ${LOG_FILE}"
    echo "OpenFlex recorder log: ${LOG_FILE}" > "${LOG_FILE}"
    echo "Command: ${LEROBOT_PYTHON} ${LEROBOT_RECORD_SCRIPT} $*" >> "${LOG_FILE}"
    echo "Started: $(date --iso-8601=seconds)" >> "${LOG_FILE}"
    exec "${LEROBOT_PYTHON}" "${LEROBOT_RECORD_SCRIPT}" "$@" 2>&1 | tee -a "${LOG_FILE}"
else
    exec "${LEROBOT_PYTHON}" "${LEROBOT_RECORD_SCRIPT}" "$@"
fi
