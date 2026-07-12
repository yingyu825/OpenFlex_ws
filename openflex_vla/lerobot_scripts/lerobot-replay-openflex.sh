#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OPENFLEX_VLA_SRC="$(cd "${SCRIPT_DIR}/.." && pwd)"
WORKSPACE_ROOT="$(cd "${OPENFLEX_VLA_SRC}/../.." && pwd)"

LEROBOT_REPLAY="${LEROBOT_REPLAY:-$HOME/anaconda3/envs/lerobot/bin/lerobot-replay}"

if [[ ! -x "${LEROBOT_REPLAY}" ]]; then
    echo "LeRobot replay not found: ${LEROBOT_REPLAY}" >&2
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
# Replay executes saved actions and does not need live camera frames. Avoid
# camera timeouts blocking the action loop unless the caller explicitly opts in.
export OPENFLEX_DISABLED_CAMERAS="${OPENFLEX_DISABLED_CAMERAS-head,right_wrist,left_wrist,base}"
export OPENFLEX_CAMERA_WARMUP="${OPENFLEX_CAMERA_WARMUP-0}"

extra_args=()
passthrough_args=()
schema_config=""
camera_config=""
has_skip_send_action=false
has_base_gate=false
i=1
while [[ "${i}" -le "$#" ]]; do
    arg="${!i}"
    case "${arg}" in
        --schema_config=*|--schema-config=*)
            schema_config="${arg#*=}"
            ;;
        --schema_config|--schema-config)
            i=$((i + 1))
            if [[ "${i}" -gt "$#" ]]; then
                echo "${arg} requires a YAML path" >&2
                exit 1
            fi
            schema_config="${!i}"
            ;;
        --camera_config=*|--camera-config=*)
            camera_config="${arg#*=}"
            ;;
        --camera_config|--camera-config)
            i=$((i + 1))
            if [[ "${i}" -gt "$#" ]]; then
                echo "${arg} requires a YAML path" >&2
                exit 1
            fi
            camera_config="${!i}"
            ;;
        --robot.skip_send_action|--robot.skip_send_action=*)
            has_skip_send_action=true
            passthrough_args+=("${arg}")
            ;;
        --robot.base_replay_gate_non_base_until_base_reached|--robot.base_replay_gate_non_base_until_base_reached=*)
            has_base_gate=true
            passthrough_args+=("${arg}")
            ;;
        *)
            passthrough_args+=("${arg}")
            ;;
    esac
    i=$((i + 1))
done

if [[ -n "${schema_config}" ]]; then
    export OPENFLEX_SCHEMA_CONFIG="${schema_config}"
fi
if [[ -n "${camera_config}" ]]; then
    export OPENFLEX_CAMERA_CONFIG="${camera_config}"
fi

if [[ "${has_skip_send_action}" == false && "${OPENFLEX_REPLAY_DRY_RUN:-0}" != "1" ]]; then
    extra_args+=(--robot.skip_send_action=false)
fi
if [[ "${has_base_gate}" == false && "${OPENFLEX_REPLAY_GATE_BASE_FIRST:-1}" != "0" ]]; then
    extra_args+=(--robot.base_replay_gate_non_base_until_base_reached=true)
fi

exec "${LEROBOT_REPLAY}" "${extra_args[@]}" "${passthrough_args[@]}"
