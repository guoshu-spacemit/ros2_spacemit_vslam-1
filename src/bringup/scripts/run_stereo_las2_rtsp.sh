#!/usr/bin/env bash
# Start or stop the live camera -> LAS2 -> RTSP diagnostic pipeline.
set -eo pipefail

SCRIPT_PATH=$(readlink -f "${BASH_SOURCE[0]}")
SCRIPT_DIR=$(cd "$(dirname "${SCRIPT_PATH}")" && pwd)
# shellcheck source=/dev/null
source "${SCRIPT_DIR}/sdk_paths.sh"
WORKSPACE_ROOT=${SPACEMIT_ROBOT_WORKSPACE_ROOT:-$(spacemit_robot_default_workspace "$SCRIPT_DIR")}
RUN_DIR=${SPACEMIT_ROBOT_RUN_DIR:-${WORKSPACE_ROOT}/.run/stereo_las2_rtsp}
RUN_SUPERVISOR="${SCRIPT_DIR}/run_detached_launch.py"

spacemit_robot_sdk_paths "$WORKSPACE_ROOT"
WORKSPACE_SETUP=$SPACEMIT_ROBOT_WORKSPACE_SETUP

RUN_ROS_SETUP=${ROS_SETUP:-/opt/ros/humble/setup.bash}
# sdk_paths.sh exports the uppercase SDK overlay environment variable.
# shellcheck disable=SC2153
RUN_MPP_MESSAGES_SETUP=${MPP_MESSAGES_SETUP}
RUN_MPP_LIBRARY_DIR=${MPP_LIBRARY_DIR:-${SPACEMIT_ROBOT_SDK_PREFIX}/lib}
RUN_LAS2_LIBRARY_DIR=${LAS2_LIBRARY_DIR:-${SPACEMIT_ROBOT_SDK_PREFIX}/lib}
OPENCV_LIBRARY_DIR=${LAS2_OPENCV_LIBRARY_DIR:-/usr/lib/riscv64-linux-gnu}
ORT_LIBRARY_DIR=${LAS2_ORT_LIBRARY_DIR}
LAS2_PRELOAD=$(spacemit_robot_las2_preload "$ORT_LIBRARY_DIR")
IFS=: read -r -a LAS2_RUNTIME_FILES <<< "$LAS2_PRELOAD"
MODEL_PATH=${LAS2_MODEL_PATH}
CAMERA_CONFIG_DIR="${SPACEMIT_ROBOT_SDK_PREFIX}/share/camera_io/config"
DEFAULT_CAMERA_CONFIG="${CAMERA_CONFIG_DIR}/usb_stereo_4000x1200.json"
CALIBRATION_FILE=${SPACEMIT_ROBOT_CALIBRATION_FILE:-${CAMERA_CONFIG_DIR}/0.yaml}
CAMERA_CONFIG_SOURCE=${SPACEMIT_ROBOT_CAMERA_CONFIG_FILE:-${DEFAULT_CAMERA_CONFIG}}
INSTANCE_COUNT=${LAS2_INSTANCE_COUNT:-2}
THREADS_PER_INSTANCE=${LAS2_THREADS_PER_INSTANCE:-4}
CORE_AFFINITY=${LAS2_CORE_AFFINITY:-8;9;10;11/12;13;14;15}
PREVIEW_VISUALIZATION=${LAS2_PREVIEW_VISUALIZATION:-disparity}
PREVIEW_DISPARITY_MIN=${LAS2_PREVIEW_DISPARITY_MIN:-0.0}
PREVIEW_DISPARITY_MAX=${LAS2_PREVIEW_DISPARITY_MAX:-128.0}
RTSP_URL=${SPACEMIT_ROBOT_RTSP_URL:-rtsp://0.0.0.0:8554/stereo}
RTSP_FPS=${SPACEMIT_ROBOT_RTSP_FPS:-30}

RUN_ACTION=start
case ${1:-} in
    "")
        ;;
    --stop)
        RUN_ACTION=stop
        ;;
    --check)
        RUN_ACTION=check
        ;;
    --status)
        RUN_ACTION=status
        ;;
    *)
        echo "Usage: $(basename "$0") [--stop|--check|--status]" >&2
        exit 2
        ;;
esac

# MPP needs CMA physical-address discovery through debugfs, and LAS2 allocates
# its reusable OpenCL/EP output ring from the root-only system DMA heap on K3.
# Elevate the complete process group so camera, inference, and RTSP all use the
# same MPP/VB ownership context.  Preserve only supported runtime overrides.
if [[ ${RUN_ACTION} != check ]] && ((EUID != 0)); then
    if ! command -v sudo >/dev/null 2>&1; then
        echo "This K3 pipeline requires root access, but sudo is unavailable" >&2
        exit 1
    fi
    echo "K3 DMA/V2D access requires root; requesting sudo authentication"
    PRESERVED_VARIABLES=(
        SPACEMIT_ROBOT_SDK_ROOT SPACEMIT_ROBOT_SDK_PREFIX SPACEMIT_ROBOT_WORKSPACE_ROOT
        SPACEMIT_ROBOT_RUN_DIR SPACEMIT_ROBOT_WORKSPACE_SETUP ROS_SETUP MPP_MESSAGES_SETUP
        MPP_LIBRARY_DIR LAS2_LIBRARY_DIR LAS2_OPENCV_LIBRARY_DIR LAS2_ORT_LIBRARY_DIR
        LAS2_MODEL_PATH SPACEMIT_ROBOT_CALIBRATION_FILE SPACEMIT_ROBOT_CAMERA_CONFIG_FILE
        LAS2_INSTANCE_COUNT LAS2_THREADS_PER_INSTANCE LAS2_CORE_AFFINITY
        LAS2_PREVIEW_VISUALIZATION LAS2_PREVIEW_DISPARITY_MIN LAS2_PREVIEW_DISPARITY_MAX
        SPACEMIT_ROBOT_RTSP_URL SPACEMIT_ROBOT_RTSP_FPS SPACEMIT_ROBOT_HOST_IP
        SPACEMIT_ROBOT_CAMERA_DEVICE SPACEMIT_ROBOT_LEFT_EYE_SIDE ROS_DOMAIN_ID
    )
    PRESERVED_ENVIRONMENT=$(IFS=,; printf '%s' "${PRESERVED_VARIABLES[*]}")
    exec sudo --preserve-env="${PRESERVED_ENVIRONMENT}" -- "${SCRIPT_PATH}" "$@"
fi

if [[ ${RUN_ACTION} == stop || ${RUN_ACTION} == status ]]; then
    exec python3 "$RUN_SUPERVISOR" "$RUN_ACTION" "$RUN_DIR"
fi

for RUN_REQUIRED in \
    "${RUN_ROS_SETUP}" \
    "${RUN_MPP_MESSAGES_SETUP}" \
    "${WORKSPACE_SETUP}" \
    "${SPACEMIT_MPP_LIBRARY}" \
    "${RUN_LAS2_LIBRARY_DIR}/libstereo_matching_pipeline.so" \
    "${LAS2_RUNTIME_FILES[@]}" \
    "${MODEL_PATH}" \
    "${CAMERA_CONFIG_SOURCE}" \
    "${CALIBRATION_FILE}"; do
    [[ -e ${RUN_REQUIRED} ]] || {
        echo "Missing required runtime path: ${RUN_REQUIRED}" >&2
        exit 1
    }
done

if [[ ${RUN_ACTION} == check ]]; then
    echo "Stereo/LAS2/RTSP runtime paths are valid: ${WORKSPACE_ROOT}"
    exit 0
fi

CAMERA_DEVICE=${SPACEMIT_ROBOT_CAMERA_DEVICE:-}
if [[ -z ${CAMERA_DEVICE} ]]; then
    for VIDEO_DEVICE in /dev/video*; do
        if v4l2-ctl -d "${VIDEO_DEVICE}" --list-formats-ext 2>/dev/null |
            grep "4000x1200" >/dev/null; then
            CAMERA_DEVICE=${VIDEO_DEVICE}
            break
        fi
    done
fi
if [[ -z ${CAMERA_DEVICE} ]]; then
    echo "No 4000x1200 UVC stereo camera was found" >&2
    exit 1
fi

python3 "$RUN_SUPERVISOR" prepare "$RUN_DIR"
CAMERA_CONFIG="${RUN_DIR}/camera.json"
CAMERA_CONFIG_TEMP=$(mktemp "${RUN_DIR}/.camera.XXXXXX")
trap 'rm -f -- "$CAMERA_CONFIG_TEMP"' EXIT
python3 "${SCRIPT_DIR}/stereo_layout.py" "${CAMERA_CONFIG_SOURCE}" "${CAMERA_CONFIG_TEMP}" \
    --device "${CAMERA_DEVICE}" --calibration "${CALIBRATION_FILE}" \
    --left-eye-side "${SPACEMIT_ROBOT_LEFT_EYE_SIDE:-config}"

set +u
# This setup file is selected by the deployment, outside the source tree.
# shellcheck source=/dev/null
source "${RUN_ROS_SETUP}"
# This setup file is selected by the deployment, outside the source tree.
# shellcheck source=/dev/null
source "${RUN_MPP_MESSAGES_SETUP}"
# This setup file is selected by the deployment, outside the source tree.
# shellcheck source=/dev/null
source "${WORKSPACE_SETUP}"
set -u

export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
export LD_LIBRARY_PATH="${RUN_MPP_LIBRARY_DIR}:${RUN_LAS2_LIBRARY_DIR}:\
${OPENCV_LIBRARY_DIR}:${ORT_LIBRARY_DIR}:${LD_LIBRARY_PATH:-}"
unset LD_PRELOAD

RUN_HOST_IP=${SPACEMIT_ROBOT_HOST_IP:-}
if [[ -z ${RUN_HOST_IP} ]]; then
    RUN_HOST_IP=$(ip -4 -o address show scope global 2>/dev/null |
        awk '$4 ~ /^10\./ {sub(/\/.*/, "", $4); print $4; exit}' || true)
    RUN_HOST_IP=${RUN_HOST_IP:-$(hostname -I | awk '{print $1}')}
fi
BRINGUP_SHARE=$(ros2 pkg prefix --share bringup)
LAUNCH_PATH="${BRINGUP_SHARE}/launch/stereo_las2_rtsp_launch.py"
if [[ ! -f ${LAUNCH_PATH} ]]; then
    echo "Missing launch file: ${LAUNCH_PATH}" >&2
    exit 1
fi
# The pre-start shell expands its own camera configuration arguments.
# shellcheck disable=SC2016
python3 "$RUN_SUPERVISOR" start "$RUN_DIR" --before-start bash -ec '
    if command -v spacemit-tcm-smi >/dev/null 2>&1; then
        env -u LD_PRELOAD spacemit-tcm-smi -c
    fi
    mv -fT -- "$1" "$2"
' prepare "$CAMERA_CONFIG_TEMP" "$CAMERA_CONFIG" -- \
    stack launch.log python3 "${SCRIPT_DIR}/run_checked_launch.py" \
    --status-file "${RUN_DIR}/pipeline-status.json" "$LAUNCH_PATH" \
    camera_config_file:="${CAMERA_CONFIG}" \
    camera_ld_preload:="${SPACEMIT_MPP_LIBRARY}" \
    las2_ld_preload:="${LAS2_PRELOAD}" \
    calibration_file:="${CALIBRATION_FILE}" \
    model_path:="${MODEL_PATH}" \
    las2_instance_count:="${INSTANCE_COUNT}" \
    las2_threads_per_instance:="${THREADS_PER_INSTANCE}" \
    las2_core_affinity:="${CORE_AFFINITY}" \
    preview_visualization:="${PREVIEW_VISUALIZATION}" \
    preview_disparity_min:="${PREVIEW_DISPARITY_MIN}" \
    preview_disparity_max:="${PREVIEW_DISPARITY_MAX}" \
    rtsp_url:="${RTSP_URL}" \
    rtsp_fps:="${RTSP_FPS}"

echo "Stereo/LAS2/RTSP submitted. Use --status to inspect the launch state."
echo "Camera: ${CAMERA_DEVICE}"
echo "RTSP: ${RTSP_URL/0.0.0.0/${RUN_HOST_IP}}"
echo "Log: ${RUN_DIR}/launch.log"
