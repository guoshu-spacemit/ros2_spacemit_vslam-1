#!/usr/bin/env bash
# Foreground offline replay; Ctrl-C stops both processes and drains VIO output.
set -eo pipefail
if [[ $# -lt 2 ]]; then
    echo "Usage: $0 RECORDING_DIRECTORY NEW_OUTPUT_DIRECTORY [name:=value ...]" >&2
    exit 2
fi
SESSION_DIR=$(realpath -e -- "$1")
RUN_OUTPUT_DIR=$(realpath -m -- "$2")
shift 2
SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
# shellcheck source=/dev/null
source "$SCRIPT_DIR/sdk_paths.sh"
WORKSPACE_ROOT=${SPACEMIT_ROBOT_WORKSPACE_ROOT:-$(spacemit_robot_default_workspace "$SCRIPT_DIR")}
spacemit_robot_sdk_paths "$WORKSPACE_ROOT"
# This setup file is selected by the deployment, outside the source tree.
# shellcheck source=/dev/null
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
# shellcheck source=/dev/null
source "$SPACEMIT_ROBOT_WORKSPACE_SETUP"
set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
MPP_DIR=${MPP_LIBRARY_DIR:-${SPACEMIT_ROBOT_SDK_PREFIX}/lib}
VIO_DIR=${SPACEMIT_VSLAM_LIBRARY_DIR:-${SPACEMIT_ROBOT_SDK_PREFIX}/lib}
export LD_LIBRARY_PATH="${MPP_DIR}:${VIO_DIR}:${SPACEMIT_ROBOT_SDK_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
unset LD_PRELOAD
if [[ -e "$RUN_OUTPUT_DIR" || -e "${RUN_OUTPUT_DIR}.launch.log" ]]; then
    echo "Replay output/log already exists: $RUN_OUTPUT_DIR" >&2
    exit 2
fi
mkdir -p -- "$(dirname -- "$RUN_OUTPUT_DIR")"
INPUT_CHECK_OPTIONS=(--allow-legacy-video-summary)
ros2 run bringup check_vio_recording.py "$SESSION_DIR" "${INPUT_CHECK_OPTIONS[@]}"
set +e
ros2 launch bringup vio_replay_launch.py \
    session_directory:="$SESSION_DIR" output_directory:="$RUN_OUTPUT_DIR" \
    camera_ld_preload:="${SPACEMIT_MPP_LIBRARY}" "$@" 2>&1 | tee "${RUN_OUTPUT_DIR}.launch.log"
PIPELINE_STATUS=("${PIPESTATUS[@]}")
set -e
[[ ! -d "$RUN_OUTPUT_DIR" ]] || mv -- "${RUN_OUTPUT_DIR}.launch.log" "$RUN_OUTPUT_DIR/launch.log"
[[ ${PIPELINE_STATUS[0]} -eq 0 ]] || exit "${PIPELINE_STATUS[0]}"
[[ ${PIPELINE_STATUS[1]} -eq 0 ]] || exit "${PIPELINE_STATUS[1]}"
exec ros2 run bringup check_vio_replay.py "$SESSION_DIR" "$RUN_OUTPUT_DIR"
