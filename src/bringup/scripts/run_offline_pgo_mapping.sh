#!/usr/bin/env bash
# Generate a navigation site from an original K3 stereo MP4.
set -eo pipefail
if [[ $# -lt 2 ]]; then
    echo "Usage: $0 VIDEO.mp4 NEW_SITE_DIRECTORY [calibration_file:=FILE] [name:=value ...]" >&2
    exit 2
fi
VIDEO=$(realpath -e -- "$1")
SITE=$(realpath -m -- "$2")
shift 2
SCRIPT_DIR=$(cd -- "$(dirname -- "$0")" && pwd)
# shellcheck source=/dev/null
source "$SCRIPT_DIR/sdk_paths.sh"
WORKSPACE_ROOT=${SPACEMIT_ROBOT_WORKSPACE_ROOT:-$(spacemit_robot_default_workspace "$SCRIPT_DIR")}
spacemit_robot_sdk_paths "$WORKSPACE_ROOT"
# shellcheck source=/dev/null
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
# shellcheck source=/dev/null
if [[ $SPACEMIT_ROBOT_WORKSPACE_SETUP == "$SPACEMIT_ROBOT_SDK_PREFIX/setup.bash" &&
      -r $SPACEMIT_ROBOT_SDK_PREFIX/local_setup.bash ]]; then
    # The ROS underlay is already loaded. A cross-built prefix can refer to its build sysroot.
    source "$SPACEMIT_ROBOT_SDK_PREFIX/local_setup.bash"
else
    source "$SPACEMIT_ROBOT_WORKSPACE_SETUP"
fi
unset LD_PRELOAD
exec ros2 launch bringup offline_pgo_mapping_launch.py \
    input_file:="$VIDEO" site_directory:="$SITE" "$@"
