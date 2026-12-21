#!/usr/bin/env bash
# Start the live USB-stereo VIO, RTSP, and Foxglove stack on the K3 board.
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
RUN_DIR=${SPACEMIT_ROBOT_RUN_DIR:-/tmp/live_vio}
case ${1:-} in
    --stop|--status)
        exec python3 "$SCRIPT_DIR/run_detached_launch.py" "${1#--}" "$RUN_DIR"
        ;;
    "")
        ;;
    *)
        echo "Usage: $(basename "$0") [--stop|--status]" >&2
        exit 2
        ;;
esac

# shellcheck source=/dev/null
source "${SCRIPT_DIR}/sdk_paths.sh"
WORKSPACE_ROOT=${SPACEMIT_ROBOT_WORKSPACE_ROOT:-$(spacemit_robot_default_workspace "$SCRIPT_DIR")}
spacemit_robot_sdk_paths "$WORKSPACE_ROOT"

RUN_ROS_SETUP=${ROS_SETUP:-/opt/ros/humble/setup.bash}
RUN_MPP_MESSAGES_SETUP=${MPP_MESSAGES_SETUP:-$SPACEMIT_ROBOT_WORKSPACE_SETUP}
RUN_MPP_LIBRARY_DIR=${MPP_LIBRARY_DIR:-${SPACEMIT_ROBOT_SDK_PREFIX}/lib}
RUN_SPACEMIT_VSLAM_LIBRARY_DIR=${SPACEMIT_VSLAM_LIBRARY_DIR:-${SPACEMIT_ROBOT_SDK_PREFIX}/lib}
RUN_FOXGLOVE_RUNNER=${FOXGLOVE_RUNNER:-}
DOMAIN_ID=${ROS_DOMAIN_ID:-0}
RUN_HOST_IP=${SPACEMIT_ROBOT_HOST_IP:-$(hostname -I | awk '{print $1}')}

CAMERA_EXECUTABLE="${SPACEMIT_ROBOT_SDK_PREFIX}/lib/camera_io/camera_mpp_publisher"
VIO_EXECUTABLE="${SPACEMIT_ROBOT_SDK_PREFIX}/lib/vio/vio_node"
RTSP_EXECUTABLE="${SPACEMIT_ROBOT_SDK_PREFIX}/lib/mpp_rtsp/mpp_rtsp_node"
RTSP_OPTIONS=(-p overlay_enabled:=false)
if [[ ! -x "$RTSP_EXECUTABLE" ]]; then
    RTSP_EXECUTABLE="${SPACEMIT_ROBOT_SDK_PREFIX}/lib/rtsp_preview/rtsp_preview_node"
    RTSP_OPTIONS=()
fi
CAMERA_CONFIG_DIR="${SPACEMIT_ROBOT_SDK_PREFIX}/share/camera_io/config"
CAMERA_CONFIG=${CAMERA_CONFIG_FILE:-"${CAMERA_CONFIG_DIR}/usb_stereo_4000x1200.json"}
RUN_CALIBRATION_FILE=${CALIBRATION_FILE:-"${CAMERA_CONFIG_DIR}/0.yaml"}

if [[ -z ${FOXGLOVE_RUNNER:-} ]]; then
    echo "Set FOXGLOVE_RUNNER to the required deployment file." >&2
    exit 1
fi

for RUN_REQUIRED in "$RUN_ROS_SETUP" "$RUN_MPP_MESSAGES_SETUP" "$SPACEMIT_ROBOT_WORKSPACE_SETUP" \
    "$CAMERA_CONFIG" "$RUN_CALIBRATION_FILE" "${SPACEMIT_MPP_LIBRARY}"; do
    [[ -f $RUN_REQUIRED ]] || { echo "Missing required file: $RUN_REQUIRED" >&2; exit 1; }
done
for RUN_EXECUTABLE in "$CAMERA_EXECUTABLE" "$VIO_EXECUTABLE" \
    "$RTSP_EXECUTABLE" "$RUN_FOXGLOVE_RUNNER"; do
    [[ -f $RUN_EXECUTABLE && -x $RUN_EXECUTABLE ]] || {
        echo "Executable required: $RUN_EXECUTABLE" >&2
        exit 1
    }
done

# ROS setup scripts read optional variables without default values, which is
# incompatible with this launcher's `set -u` policy.
set +u
# This setup file is selected by the deployment, outside the source tree.
# shellcheck source=/dev/null
source "${RUN_ROS_SETUP}"
# This setup file is selected by the deployment, outside the source tree.
# shellcheck source=/dev/null
source "${RUN_MPP_MESSAGES_SETUP}"
# shellcheck source=/dev/null
source "$SPACEMIT_ROBOT_WORKSPACE_SETUP"
set -u
export ROS_DOMAIN_ID=${DOMAIN_ID}
export LD_LIBRARY_PATH="${RUN_MPP_LIBRARY_DIR}:${RUN_SPACEMIT_VSLAM_LIBRARY_DIR}:\
${LD_LIBRARY_PATH:-}"
export LD_PRELOAD="${SPACEMIT_MPP_LIBRARY}${LD_PRELOAD:+:${LD_PRELOAD}}"

python3 "$SCRIPT_DIR/run_detached_launch.py" start "$RUN_DIR" -- \
    live live.log "${CAMERA_EXECUTABLE}" --ros-args \
        -r __node:=camera_io \
        -p "left_eye_side:=${SPACEMIT_ROBOT_LEFT_EYE_SIDE:-config}" \
        -p "config_file:=${CAMERA_CONFIG}" -p autostart:=true \
    ::: vio live.log env -u SPACEMIT_COSPLACE_CONFIG -u SPACEMIT_COSPLACE_MODEL \
        -u SPACEMIT_LEARNED_MANIFEST SPACEMIT_VSLAM_MODEL_DIR=/dev/null \
        "${VIO_EXECUTABLE}" --ros-args \
        -r __node:=vio \
        -p "calibration_file:=${RUN_CALIBRATION_FILE}" \
        -p "imu_calibration_file:=${RUN_CALIBRATION_FILE}" \
        -p "camera_config_file:=${CAMERA_CONFIG}" \
        -p image_width:=640 -p image_height:=400 \
        -p use_imu:=true -p asynchronous_processing:=true \
        -p slam_enabled:=true \
        -p image_queue_depth:=1 -p sync_queue_depth:=2 \
        -p publish_features:=false \
    ::: rtsp live.log "${RTSP_EXECUTABLE}" --ros-args \
        -r __node:=mpp_rtsp \
        -p input_topic:=/camera/left/frame_desc \
        -p fps:=60 -p codec:=h264 \
        -p rtsp_url:=rtsp://0.0.0.0:8554/live \
        "${RTSP_OPTIONS[@]}" -p feature_overlay_enabled:=false \
    ::: foxglove foxglove.log env \
        ROS_DOMAIN_ID="${ROS_DOMAIN_ID}" \
        TOPIC_WHITELIST="['^/vio/pose/image$','^/vio/pose/imu$','^/vio/trajectory$',\
'^/vio/visualization$','^/slam/pose/image$','^/slam/trajectory$','^/tf$','^/tf_static$',\
'^/rosout$']" \
        BEST_EFFORT_QOS_TOPIC_WHITELIST="['^/vio/pose/image$','^/vio/pose/imu$',\
'^/vio/trajectory$','^/slam/pose/image$','^/slam/trajectory$']" \
        "${RUN_FOXGLOVE_RUNNER}" --domain-id "${ROS_DOMAIN_ID}"

echo 'Live VIO submitted. Use --status to inspect the launch state.'
echo "Foxglove: ws://${RUN_HOST_IP}:8765"
echo "RTSP:     rtsp://${RUN_HOST_IP}:8554/live"
echo "Logs:     ${RUN_DIR}/live.log and ${RUN_DIR}/foxglove.log"
