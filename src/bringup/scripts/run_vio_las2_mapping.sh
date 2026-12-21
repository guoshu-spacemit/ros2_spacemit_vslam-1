#!/usr/bin/env bash
# Start or stop the live MPP -> VIO -> LAS2 -> RVV spacemit_mapping -> Foxglove stack.
set -euo pipefail

SCRIPT_PATH=$(readlink -f "${BASH_SOURCE[0]}")
SCRIPT_DIR=$(cd "$(dirname "${SCRIPT_PATH}")" && pwd)
# shellcheck source=/dev/null
source "${SCRIPT_DIR}/sdk_paths.sh"
WORKSPACE_ROOT=${SPACEMIT_ROBOT_WORKSPACE_ROOT:-$(spacemit_robot_default_workspace "$SCRIPT_DIR")}
RUN_DIR=${SPACEMIT_ROBOT_RUN_DIR:-/tmp/vio_las2_mapping}
RUN_SUPERVISOR="${SCRIPT_DIR}/run_detached_launch.py"

case ${1:-} in
    --stop) exec python3 "$RUN_SUPERVISOR" stop "$RUN_DIR" ;;
    --status) exec python3 "$RUN_SUPERVISOR" status "$RUN_DIR" ;;
    "") ;;
    *)
        echo "Usage: $(basename "$0") [--stop|--status]" >&2
        exit 2
        ;;
esac

spacemit_robot_sdk_paths "$WORKSPACE_ROOT"
WORKSPACE_SETUP=$SPACEMIT_ROBOT_WORKSPACE_SETUP

RUN_ROS_SETUP=${ROS_SETUP:-/opt/ros/humble/setup.bash}
RUN_MPP_MESSAGES_SETUP=${MPP_MESSAGES_SETUP:-$SPACEMIT_ROBOT_WORKSPACE_SETUP}
RUN_MPP_LIBRARY_DIR=${MPP_LIBRARY_DIR:-${SPACEMIT_ROBOT_SDK_PREFIX}/lib}
RUN_SPACEMIT_VSLAM_LIBRARY_DIR=${SPACEMIT_VSLAM_LIBRARY_DIR:-${SPACEMIT_ROBOT_SDK_PREFIX}/lib}
RUN_LAS2_LIBRARY_DIR=${LAS2_LIBRARY_DIR:-${SPACEMIT_ROBOT_SDK_PREFIX}/lib}
OPENCV_LIBRARY_DIR=${LAS2_OPENCV_LIBRARY_DIR:-/usr/lib/$(gcc -dumpmachine)}
ORT_LIBRARY_DIR=${LAS2_ORT_LIBRARY_DIR}
LAS2_PRELOAD=$(spacemit_robot_las2_preload "$ORT_LIBRARY_DIR")
IFS=: read -r -a LAS2_RUNTIME_FILES <<< "$LAS2_PRELOAD"
MODEL_PATH=${LAS2_MODEL_PATH:-}
CAMERA_CONFIG_DIR="${SPACEMIT_ROBOT_SDK_PREFIX}/share/camera_io/config"
CALIBRATION_FILE=${SPACEMIT_ROBOT_CALIBRATION_FILE:-${CAMERA_CONFIG_DIR}/0.yaml}
CAMERA_CONFIG_FILE=${SPACEMIT_ROBOT_CAMERA_CONFIG_FILE:-}
RUN_INPUT_FILE=${SPACEMIT_ROBOT_INPUT_FILE:-}
RUN_LAS2_INSTANCE_COUNT=${LAS2_INSTANCE_COUNT:-2}
RUN_LAS2_THREADS_PER_INSTANCE=${LAS2_THREADS_PER_INSTANCE:-4}
RUN_LAS2_WARMUP_ITERATIONS=${LAS2_WARMUP_ITERATIONS:-2}
RUN_LAS2_CORE_AFFINITY=${LAS2_CORE_AFFINITY:-8;9;10;11/12;13;14;15}
RUN_LAS2_PREVIEW_VISUALIZATION=${LAS2_PREVIEW_VISUALIZATION:-depth}
RUN_LAS2_PREVIEW_DISPARITY_MIN=${LAS2_PREVIEW_DISPARITY_MIN:-0.0}
RUN_LAS2_PREVIEW_DISPARITY_MAX=${LAS2_PREVIEW_DISPARITY_MAX:-128.0}
RUN_LAS2_PREVIEW_DEPTH_MIN_M=${LAS2_PREVIEW_DEPTH_MIN_M:-0.0}
RUN_LAS2_PREVIEW_DEPTH_MAX_M=${LAS2_PREVIEW_DEPTH_MAX_M:-5.0}
ASYNCHRONOUS_PROCESSING=${SPACEMIT_ROBOT_ASYNCHRONOUS_PROCESSING:-true}
SLICE_THICKNESS_M=${SPACEMIT_ROBOT_SLICE_THICKNESS_M:-0.05}
DEFAULT_DECAY_FACTOR=${ESDF_INVALID_DEPTH_DECAY_FACTOR:-0.8}
INVALID_DEPTH_DECAY_FACTOR=${SPACEMIT_ROBOT_INVALID_DEPTH_DECAY_FACTOR:-$DEFAULT_DECAY_FACTOR}
RENDER_TSDF_INTERPOLATED_POINTS=${SPACEMIT_ROBOT_RENDER_TSDF_INTERPOLATED_POINTS:-false}
RECORD_ENABLED=${SPACEMIT_ROBOT_RECORD_ENABLED:-false}
RECORD_USE_SOURCE_TIMESTAMPS=${SPACEMIT_ROBOT_RECORD_USE_SOURCE_TIMESTAMPS:-false}
RECORD_TIMESTAMP_TOPIC=${SPACEMIT_ROBOT_RECORD_TIMESTAMP_TOPIC:-/camera/full/frame_desc}
RECORD_TIMESTAMP_USE_FRAME_PTS=${SPACEMIT_ROBOT_RECORD_TIMESTAMP_USE_FRAME_PTS:-true}
RECORD_TIMESTAMP_ORIGIN_ZERO=${SPACEMIT_ROBOT_RECORD_TIMESTAMP_ORIGIN_ZERO:-}
DEFAULT_RECORD_PATTERN=${WORKSPACE_ROOT}/recordings/esdf_%Y%m%d_%H%M%S.mp4
RECORD_OUTPUT_PATTERN=${SPACEMIT_ROBOT_RECORD_OUTPUT_PATTERN:-$DEFAULT_RECORD_PATTERN}
RECORD_FPS=${SPACEMIT_ROBOT_RECORD_FPS:-60}
RECORD_BITRATE_BPS=${SPACEMIT_ROBOT_RECORD_BITRATE_BPS:-8000000}
RECORD_GOP=${SPACEMIT_ROBOT_RECORD_GOP:-60}
RECORD_POOL_DEPTH=${SPACEMIT_ROBOT_RECORD_POOL_DEPTH:-8}
RECORD_VENC_CHANNEL=${SPACEMIT_ROBOT_RECORD_VENC_CHANNEL:-2}
RECORD_MUX_CHANNEL=${SPACEMIT_ROBOT_RECORD_MUX_CHANNEL:-2}
RECORD_WAIT_FOR_MAP=${SPACEMIT_ROBOT_RECORD_WAIT_FOR_MAP:-false}
RUN_FOXGLOVE_RUNNER=${FOXGLOVE_RUNNER:-}
RUN_HOST_IP=${SPACEMIT_ROBOT_HOST_IP:-$(hostname -I | awk '{print $1}')}

if [[ -z ${RECORD_TIMESTAMP_ORIGIN_ZERO} ]]; then
    if [[ -n ${SPACEMIT_ROBOT_INPUT_FILE:-} ]]; then
        RECORD_TIMESTAMP_ORIGIN_ZERO=true
    else
        RECORD_TIMESTAMP_ORIGIN_ZERO=false
    fi
fi

for RUNTIME_VARIABLE in LAS2_MODEL_PATH SPACEMIT_ROBOT_CALIBRATION_FILE FOXGLOVE_RUNNER; do
    if [[ -z ${!RUNTIME_VARIABLE:-} ]]; then
        echo "Set $RUNTIME_VARIABLE to the required deployment file." >&2
        exit 1
    fi
done

for RUN_REQUIRED in \
    "${RUN_ROS_SETUP}" \
    "${RUN_MPP_MESSAGES_SETUP}" \
    "${WORKSPACE_SETUP}" \
    "${SPACEMIT_MPP_LIBRARY}" \
    "${RUN_LAS2_LIBRARY_DIR}/libstereo_matching_pipeline.so" \
    "${LAS2_RUNTIME_FILES[@]}" \
    "${MODEL_PATH}" \
    "${CALIBRATION_FILE}"; do
    [[ -e ${RUN_REQUIRED} ]] || {
        echo "Missing required reconstruction runtime path: ${RUN_REQUIRED}" >&2
        exit 1
    }
done
if [[ ! -f ${RUN_FOXGLOVE_RUNNER} || ! -x ${RUN_FOXGLOVE_RUNNER} ]]; then
    echo "Foxglove runner must be executable: ${RUN_FOXGLOVE_RUNNER}" >&2
    exit 1
fi
if [[ -n ${RUN_INPUT_FILE} && ! -f ${RUN_INPUT_FILE} ]]; then
    echo "Missing input file: ${RUN_INPUT_FILE}" >&2
    exit 1
fi

set +u
# This setup file is selected by the deployment, outside the source tree.
# shellcheck source=/dev/null
source "${RUN_ROS_SETUP}"
# This setup file is selected by the deployment, outside the source tree.
# shellcheck source=/dev/null
source "${RUN_MPP_MESSAGES_SETUP}"
# shellcheck source=/dev/null
source "${WORKSPACE_SETUP}"
set -u

BRINGUP_SHARE=$(ros2 pkg prefix --share bringup)
LAUNCH_PATH="${BRINGUP_SHARE}/launch/vio_las2_mapping_launch.py"
if [[ ! -f ${LAUNCH_PATH} ]]; then
    echo "Missing launch file: ${LAUNCH_PATH}" >&2
    exit 1
fi
export LD_LIBRARY_PATH="${SPACEMIT_ROBOT_SDK_PREFIX}/lib:${RUN_MPP_LIBRARY_DIR}:\
${RUN_SPACEMIT_VSLAM_LIBRARY_DIR}:${RUN_LAS2_LIBRARY_DIR}:${OPENCV_LIBRARY_DIR}:\
${ORT_LIBRARY_DIR}:${LD_LIBRARY_PATH:-}"
unset LD_PRELOAD

LAUNCH_ARGUMENTS=(
    input_file:="${RUN_INPUT_FILE}"
    left_eye_side:="${SPACEMIT_ROBOT_LEFT_EYE_SIDE:-config}"
    camera_ld_preload:="${SPACEMIT_MPP_LIBRARY}"
    las2_ld_preload:="${LAS2_PRELOAD}"
    model_path:="${MODEL_PATH}"
    calibration_file:="${CALIBRATION_FILE}"
    las2_instance_count:="${RUN_LAS2_INSTANCE_COUNT}"
    las2_threads_per_instance:="${RUN_LAS2_THREADS_PER_INSTANCE}"
    las2_warmup_iterations:="${RUN_LAS2_WARMUP_ITERATIONS}"
    las2_core_affinity:="${RUN_LAS2_CORE_AFFINITY}"
    las2_preview_visualization:="${RUN_LAS2_PREVIEW_VISUALIZATION}"
    las2_preview_disparity_min:="${RUN_LAS2_PREVIEW_DISPARITY_MIN}"
    las2_preview_disparity_max:="${RUN_LAS2_PREVIEW_DISPARITY_MAX}"
    las2_preview_depth_min_m:="${RUN_LAS2_PREVIEW_DEPTH_MIN_M}"
    las2_preview_depth_max_m:="${RUN_LAS2_PREVIEW_DEPTH_MAX_M}"
    asynchronous_processing:="${ASYNCHRONOUS_PROCESSING}"
    record_enabled:="${RECORD_ENABLED}"
    record_use_source_timestamps:="${RECORD_USE_SOURCE_TIMESTAMPS}"
    record_timestamp_topic:="${RECORD_TIMESTAMP_TOPIC}"
    record_timestamp_use_frame_pts:="${RECORD_TIMESTAMP_USE_FRAME_PTS}"
    record_timestamp_origin_zero:="${RECORD_TIMESTAMP_ORIGIN_ZERO}"
    record_output_pattern:="${RECORD_OUTPUT_PATTERN}"
    record_fps:="${RECORD_FPS}"
    record_bitrate_bps:="${RECORD_BITRATE_BPS}"
    record_gop:="${RECORD_GOP}"
    record_pool_depth:="${RECORD_POOL_DEPTH}"
    record_venc_channel:="${RECORD_VENC_CHANNEL}"
    record_mux_channel:="${RECORD_MUX_CHANNEL}"
    record_wait_for_map:="${RECORD_WAIT_FOR_MAP}"
    gravity_align_map:=true
    follow_slice_height:=true
    slice_thickness_m:="${SLICE_THICKNESS_M}"
    projective_tsdf_integrator_invalid_depth_decay_factor:="${INVALID_DEPTH_DECAY_FACTOR}"
    depth_subsampling_factor:=1
    max_integration_distance_m:=3.0
    truncation_distance_m:=0.15
    publish_las2_preview:=true
    render_tsdf_interpolated_points:="${RENDER_TSDF_INTERPOLATED_POINTS}"
    render_max_blocks:=8192
    render_point_size:=8.0
)
if [[ -n ${CAMERA_CONFIG_FILE} ]]; then
    LAUNCH_ARGUMENTS+=(camera_config_file:="${CAMERA_CONFIG_FILE}")
fi

# Clear TCM only after the previous stack has released its resources.
python3 "$RUN_SUPERVISOR" start "$RUN_DIR" --before-start bash -ec '
    if command -v spacemit-tcm-smi >/dev/null 2>&1; then
        env -u LD_PRELOAD spacemit-tcm-smi -c
    fi
' -- \
    stack launch.log python3 "${SCRIPT_DIR}/run_checked_launch.py" \
    --status-file "${RUN_DIR}/pipeline-status.json" "$LAUNCH_PATH" "${LAUNCH_ARGUMENTS[@]}" \
    ::: bridge foxglove.log env -u LD_PRELOAD -u LD_LIBRARY_PATH \
    ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
    TOPIC_WHITELIST="['^/vio/pose/image$','^/vio/pose/imu$','^/vio/trajectory$',\
'^/vio/visualization$','^/tf$','^/tf_static$','^/esdf/colored_pointcloud$','^/rosout$']" \
    BEST_EFFORT_QOS_TOPIC_WHITELIST="['^/vio/pose/image$','^/vio/pose/imu$',\
'^/vio/trajectory$','^/esdf/colored_pointcloud$']" \
    "${RUN_FOXGLOVE_RUNNER}" --domain-id "${ROS_DOMAIN_ID:-0}"

echo "RVV reconstruction submitted. Use --status to inspect the launch state."
echo "SpaceMIT ONNX Runtime library directory: ${ORT_LIBRARY_DIR}"
echo "Foxglove: ws://${RUN_HOST_IP}:8765"
echo "Logs: ${RUN_DIR}/launch.log and ${RUN_DIR}/foxglove.log"
