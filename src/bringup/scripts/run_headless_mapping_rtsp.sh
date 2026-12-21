#!/usr/bin/env bash
# Start or stop live stereo/VIO/LAS2/ESDF with a left-camera RTSP output.
set -eo pipefail
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}

SCRIPT_PATH=$(readlink -f "${BASH_SOURCE[0]}")
SCRIPT_DIR=$(cd "$(dirname "${SCRIPT_PATH}")" && pwd)
# shellcheck source=/dev/null
source "${SCRIPT_DIR}/sdk_paths.sh"
WORKSPACE_ROOT=${SPACEMIT_ROBOT_WORKSPACE_ROOT:-$(spacemit_robot_default_workspace "$SCRIPT_DIR")}
RUN_DIR=${SPACEMIT_ROBOT_RUN_DIR:-/tmp/headless_mapping_rtsp}
RUN_SUPERVISOR="${SCRIPT_DIR}/run_detached_launch.py"

spacemit_robot_sdk_paths "$WORKSPACE_ROOT"
WORKSPACE_SETUP=$SPACEMIT_ROBOT_WORKSPACE_SETUP

RUN_ROS_SETUP=${ROS_SETUP:-/opt/ros/humble/setup.bash}
# sdk_paths.sh exports the uppercase SDK overlay environment variable.
# shellcheck disable=SC2153
RUN_MPP_MESSAGES_SETUP=${MPP_MESSAGES_SETUP}
RUN_MPP_LIBRARY_DIR=${MPP_LIBRARY_DIR:-${SPACEMIT_ROBOT_SDK_PREFIX}/lib}
RUN_SPACEMIT_VSLAM_LIBRARY_DIR=${SPACEMIT_VSLAM_LIBRARY_DIR:-${SPACEMIT_ROBOT_SDK_PREFIX}/lib}
RUN_LAS2_LIBRARY_DIR=${LAS2_LIBRARY_DIR:-${SPACEMIT_ROBOT_SDK_PREFIX}/lib}
OPENCV_LIBRARY_DIR=${LAS2_OPENCV_LIBRARY_DIR:-/usr/lib/riscv64-linux-gnu}
ORT_LIBRARY_DIR=${LAS2_ORT_LIBRARY_DIR}
LAS2_PRELOAD=$(spacemit_robot_las2_preload "$ORT_LIBRARY_DIR")
IFS=: read -r -a LAS2_RUNTIME_FILES <<< "$LAS2_PRELOAD"
MODEL_PATH=${LAS2_MODEL_PATH}
CAMERA_CONFIG_DIR="${SPACEMIT_ROBOT_SDK_PREFIX}/share/camera_io/config"
CALIBRATION_FILE=${SPACEMIT_ROBOT_CALIBRATION_FILE:-${CAMERA_CONFIG_DIR}/0.yaml}
DEFAULT_CAMERA_CONFIG="${CAMERA_CONFIG_DIR}/usb_stereo_4000x1200.json"
CAMERA_CONFIG_SOURCE=${SPACEMIT_ROBOT_CAMERA_CONFIG_FILE:-$DEFAULT_CAMERA_CONFIG}
DISPLAY_WIDTH=${ESDF_STREAM_WIDTH:-1280}
DISPLAY_HEIGHT=${ESDF_STREAM_HEIGHT:-720}
SLICE_THICKNESS_M=${ESDF_SLICE_THICKNESS_M:-0.20}
SLICE_HEIGHT_OFFSET_M=${ESDF_SLICE_HEIGHT_OFFSET_M:--0.10}
MAX_INTEGRATION_DISTANCE_M=${ESDF_MAX_INTEGRATION_DISTANCE_M:-3.0}
INVALID_DEPTH_DECAY_FACTOR=${ESDF_INVALID_DEPTH_DECAY_FACTOR:-0.8}
RUN_HOST_IP=${SPACEMIT_ROBOT_HOST_IP:-$(hostname -I | awk '{print $1}')}
RUN_LAS2_INSTANCE_COUNT=${LAS2_INSTANCE_COUNT:-1}
RUN_LAS2_THREADS_PER_INSTANCE=${LAS2_THREADS_PER_INSTANCE:-8}
RUN_LAS2_CORE_AFFINITY=${LAS2_CORE_AFFINITY:-8;9;10;11;12;13;14;15}
ENABLE_MAPPING=${SPACEMIT_ROBOT_ENABLE_MAPPING:-true}
ENABLE_RTSP=${SPACEMIT_ROBOT_ENABLE_RTSP:-true}
ENABLE_ESDF_RTSP=${SPACEMIT_ROBOT_ENABLE_ESDF_RTSP:-false}
PUBLISH_LAS2_PREVIEW=${SPACEMIT_ROBOT_PUBLISH_LAS2_PREVIEW:-false}
RUN_LAS2_PREVIEW_VISUALIZATION=${LAS2_PREVIEW_VISUALIZATION:-depth}
RUN_LAS2_PREVIEW_DISPARITY_MIN=${LAS2_PREVIEW_DISPARITY_MIN:-0.0}
RUN_LAS2_PREVIEW_DISPARITY_MAX=${LAS2_PREVIEW_DISPARITY_MAX:-128.0}
RTSP_INPUT_TOPIC=${SPACEMIT_ROBOT_RTSP_INPUT_TOPIC:-/camera/left/frame_desc}
RTSP_URL=${SPACEMIT_ROBOT_RTSP_URL:-rtsp://0.0.0.0:8554/left}

RUN_CHECK_ONLY=false
case ${1:-} in
    "")
        ;;
    --stop)
        exec python3 "$RUN_SUPERVISOR" stop "$RUN_DIR"
        ;;
    --status)
        exec python3 "$RUN_SUPERVISOR" status "$RUN_DIR"
        ;;
    --check)
        RUN_CHECK_ONLY=true
        ;;
    *)
        echo "Usage: $(basename "$0") [--stop|--check|--status]" >&2
        exit 2
        ;;
esac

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

if ${RUN_CHECK_ONLY}; then
    echo "Sensing runtime paths are valid for workspace: ${WORKSPACE_ROOT}"
    echo "SpaceMIT ONNX Runtime library directory: ${ORT_LIBRARY_DIR}"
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

export LD_LIBRARY_PATH="${RUN_MPP_LIBRARY_DIR}:${RUN_SPACEMIT_VSLAM_LIBRARY_DIR}:\
${RUN_LAS2_LIBRARY_DIR}:${OPENCV_LIBRARY_DIR}:${ORT_LIBRARY_DIR}:${LD_LIBRARY_PATH:-}"
unset LD_PRELOAD

LAUNCH_FILE=vio_las2_mapping_launch.py
RECORD_ARGUMENTS=()
if [[ -n ${SPACEMIT_ROBOT_RECORD_SESSION_DIR:-} ]]; then
    LAUNCH_FILE=vio_record_launch.py
    RECORD_ARGUMENTS+=("session_directory:=${SPACEMIT_ROBOT_RECORD_SESSION_DIR}"
                       "record_vio:=${SPACEMIT_ROBOT_RECORD_VIO:-true}")
fi

BRINGUP_SHARE=$(ros2 pkg prefix --share bringup)
LAUNCH_PATH="${BRINGUP_SHARE}/launch/${LAUNCH_FILE}"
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
    --status-file "${RUN_DIR}/pipeline-status.json" "$LAUNCH_PATH" "${RECORD_ARGUMENTS[@]}" \
    camera_config_file:="${CAMERA_CONFIG}" \
    camera_ld_preload:="${SPACEMIT_MPP_LIBRARY}" \
    las2_ld_preload:="${LAS2_PRELOAD}" \
    model_path:="${MODEL_PATH}" \
    calibration_file:="${CALIBRATION_FILE}" \
    las2_instance_count:="${RUN_LAS2_INSTANCE_COUNT}" \
    las2_threads_per_instance:="${RUN_LAS2_THREADS_PER_INSTANCE}" \
    las2_core_affinity:="${RUN_LAS2_CORE_AFFINITY}" \
    asynchronous_processing:="${SPACEMIT_ROBOT_ASYNCHRONOUS_PROCESSING:-true}" \
    publish_las2_preview:="${PUBLISH_LAS2_PREVIEW}" \
    las2_preview_visualization:="${RUN_LAS2_PREVIEW_VISUALIZATION}" \
    las2_preview_disparity_min:="${RUN_LAS2_PREVIEW_DISPARITY_MIN}" \
    las2_preview_disparity_max:="${RUN_LAS2_PREVIEW_DISPARITY_MAX}" \
    enable_mapping:="${ENABLE_MAPPING}" \
    enable_rtsp:="${ENABLE_RTSP}" \
    rtsp_input_topic:="${RTSP_INPUT_TOPIC}" \
    rtsp_url:="${RTSP_URL}" \
    enable_esdf_rtsp:="${ENABLE_ESDF_RTSP}" \
    enable_gles_drm:="${ENABLE_ESDF_RTSP}" \
    headless_render:="${ENABLE_ESDF_RTSP}" \
    publish_render_output:="${ENABLE_ESDF_RTSP}" \
    render_fps:=30.0 \
    display_width:="${DISPLAY_WIDTH}" \
    display_height:="${DISPLAY_HEIGHT}" \
    gravity_align_map:=true \
    follow_slice_height:=true \
    slice_thickness_m:="${SLICE_THICKNESS_M}" \
    slice_height_offset_m:="${SLICE_HEIGHT_OFFSET_M}" \
    depth_subsampling_factor:=1 \
    max_integration_distance_m:="${MAX_INTEGRATION_DISTANCE_M}" \
    projective_tsdf_integrator_invalid_depth_decay_factor:="${INVALID_DEPTH_DECAY_FACTOR}" \
    truncation_distance_m:=0.15 \
    render_point_size:=8.0

echo "Headless reconstruction submitted. Use --status to inspect the launch state."
echo "SpaceMIT ONNX Runtime library directory: ${ORT_LIBRARY_DIR}"
if [[ ${ENABLE_RTSP} == true ]]; then
    echo "Primary video: ${RTSP_URL/0.0.0.0/${RUN_HOST_IP}}"
fi
if [[ ${ENABLE_ESDF_RTSP} == true ]]; then
    echo "ESDF top slice (${SLICE_THICKNESS_M} m thick, offset ${SLICE_HEIGHT_OFFSET_M} m):" \
        "rtsp://${RUN_HOST_IP}:8555/esdf"
fi
echo "Log: ${RUN_DIR}/launch.log"
