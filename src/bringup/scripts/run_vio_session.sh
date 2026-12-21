#!/usr/bin/env bash
# One detached live VIO session per workspace; no algorithm or hardware tuning.
set -euo pipefail
RUN_SELF=$(realpath -e -- "${BASH_SOURCE[0]}")
SCRIPT_DIR=$(dirname -- "$RUN_SELF")
fail() { printf 'ERROR: %s\n' "$*" >&2; exit 1; }
usage() {
    cat <<'EOF'
Usage: run_vio_session.sh {start|restart|stop|status|check|control|play|pause|step} [options]
  --source live|replay|step (default live; step starts paused)
  --session DIR     Original recording directory for replay/step
  --mode auto|vo|vio (default auto: camera profile / original recording)
  --workspace DIR   Built workspace (or SPACEMIT_ROBOT_WORKSPACE_ROOT)
  --config FILE     Live profile JSON (or SPACEMIT_ROBOT_SESSION_CONFIG)
  --mapping on|off  LAS2 + TSDF + ESDF (default off)
  --slam on|off     Global SLAM / loop closure (default off)
  --record on|off   Original MJPEG + IMU + timestamps (default off)
  --agc on|off      Fixed short exposure + auto gain (default on for live; off for replay)
  --features on|off Feature image + all diagnostic text together (default off)
  --fps 30|60       Camera capture mode (default 60)

DP left image + trajectory remain active with mapping off.
Inherits ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY. Both default to 0 when unset.
Direct internal-controller use defaults to domain 0. Stop gracefully to close recordings.
check evaluates configuration/launch without opening the camera or DRM.
In a TTY, run_vio_session.sh start/restart --source step automatically opens keyboard control.
Space: play/pause; Down: next frame; Right: forward 5s; Q: detach (not stop).
Set SPACEMIT_ROBOT_REPLAY_KEYBOARD=false to keep step startup noninteractive.
Runtime overrides: ROS_SETUP_FILE, SPACEMIT_ROBOT_WORKSPACE_SETUP,
    SPACEMIT_ROBOT_CPU_AFFINITY (0-7).
The workspace may provide setup_dependencies.bash for MPP/EP/library paths.
EOF
}
[[ $# -gt 0 ]] || { usage; exit 2; }
RUN_ACTION=$1
shift
[[ $RUN_ACTION != --help && $RUN_ACTION != -h ]] || { usage; exit 0; }

runtime_environment() {
    local requested_domain=${ROS_DOMAIN_ID:-0}
    local requested_localhost=${ROS_LOCALHOST_ONLY:-0}
    # Do not accidentally inherit another workspace's runtime libraries.
    unset LD_PRELOAD AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH
    unset LD_LIBRARY_PATH PYTHONPATH ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION
    set +u
    # This setup file is selected by the deployment, outside the source tree.
    # shellcheck source=/dev/null
    source "${ROS_SETUP_FILE:-/opt/ros/humble/setup.bash}"
    if [[ -f $RUN_WORKSPACE/setup_dependencies.bash ]]; then
        # shellcheck source=/dev/null
        source "$RUN_WORKSPACE/setup_dependencies.bash"
    fi
    # This setup file is selected by the deployment, outside the source tree.
    # shellcheck source=/dev/null
    source "$SPACEMIT_ROBOT_WORKSPACE_SETUP"
    # shellcheck source=/dev/null
    source "$SCRIPT_DIR/sdk_paths.sh"
    spacemit_robot_sdk_paths "$RUN_WORKSPACE"
    set -u
    export ROS_DOMAIN_ID="$requested_domain" ROS_LOCALHOST_ONLY="$requested_localhost"
}

if [[ $RUN_ACTION == _run ]]; then
    [[ $# == 2 ]] || fail 'Invalid internal session arguments'
    RUN_WORKSPACE=$1
    export SPACEMIT_ROBOT_VIO_SESSION_DIR=$2
    # Also retain setup/affinity failures before the checked supervisor starts.
    trap 'python3 - "$SPACEMIT_ROBOT_VIO_SESSION_DIR/pipeline-status.json" <<"PY"
import json
import os
from pathlib import Path
import sys
path = Path(sys.argv[1])
temporary = path.with_name(path.name + ".new")
temporary.write_text(
    json.dumps({"state": "failed", "reason": "Service setup failed; see launch.log"}) + "\n"
)
os.replace(temporary, path)
PY
    ' EXIT
    runtime_environment
    taskset -c "${SPACEMIT_ROBOT_CPU_AFFINITY:-0-7}" true
    if [[ $(python3 -c \
        'import json,sys; print(json.load(open(sys.argv[1])).get("source", "live"))' \
            "$SPACEMIT_ROBOT_VIO_SESSION_DIR/session.json") != live ]]; then
        export SPACEMIT_ROBOT_WORKSPACE_ROOT="$RUN_WORKSPACE"
        exec taskset -c "${SPACEMIT_ROBOT_CPU_AFFINITY:-0-7}" python3 \
            "$SCRIPT_DIR/replay_session_config.py" "$SPACEMIT_ROBOT_VIO_SESSION_DIR" --run
    fi
    python3 "$SCRIPT_DIR/calibration_bundle.py" "$SPACEMIT_ROBOT_VIO_SESSION_DIR"
    LAUNCH_SHARE=$(ros2 pkg prefix --share bringup)
    [[ -f $LAUNCH_SHARE/launch/vio_session_launch.py ]] || fail 'Session launch missing'
    exec taskset -c "${SPACEMIT_ROBOT_CPU_AFFINITY:-0-7}" python3 \
        "$SCRIPT_DIR/run_checked_launch.py" \
        --status-file "$SPACEMIT_ROBOT_VIO_SESSION_DIR/pipeline-status.json" \
        "$LAUNCH_SHARE/launch/vio_session_launch.py"
fi

case $RUN_ACTION in
    start|restart|stop|status|check|control|play|pause|step) ;;
    *) usage; exit 2 ;;
esac
RUN_WORKSPACE=${SPACEMIT_ROBOT_WORKSPACE_ROOT:-}
RUN_PROFILE=${SPACEMIT_ROBOT_SESSION_CONFIG:-}
RUN_MAPPING=off
RUN_SLAM=off
RUN_RECORD=off
RUN_AGC=on
AGC_EXPLICIT=false
RUN_FPS=60
SOURCE_KIND=live
SOURCE_SESSION=
RUN_MODE=auto
FPS_EXPLICIT=false
DISPLAY_OPTIONS=(--features off)
while (( $# )); do
    [[ $# -ge 2 ]] || fail "Missing value for $1"
    case $1 in
        --source) SOURCE_KIND=$2 ;;
        --session) SOURCE_SESSION=$2 ;;
        --mode) RUN_MODE=$2 ;;
        --workspace) RUN_WORKSPACE=$2 ;;
        --config)
            [[ $RUN_ACTION != stop && $RUN_ACTION != status ]] || \
                fail "$RUN_ACTION takes only --workspace"
            RUN_PROFILE=$2 ;;
        --mapping|--slam|--record|--agc)
            [[ $RUN_ACTION != stop && $RUN_ACTION != status ]] || \
                fail "$RUN_ACTION takes only --workspace"
            [[ $2 == on || $2 == off ]] || fail "$1 requires on or off"
            case $1 in
                --mapping) RUN_MAPPING=$2 ;; --slam) RUN_SLAM=$2 ;; --record) RUN_RECORD=$2 ;;
                --agc) RUN_AGC=$2; AGC_EXPLICIT=true ;;
            esac ;;
        --features)
            [[ $RUN_ACTION != stop && $RUN_ACTION != status ]] || \
                fail "$RUN_ACTION takes only --workspace"
            [[ $2 == on || $2 == off ]] || fail "$1 requires on or off"
            DISPLAY_OPTIONS+=("$1" "$2") ;;
        --fps)
            [[ $RUN_ACTION != stop && $RUN_ACTION != status ]] || \
                fail "$RUN_ACTION takes only --workspace"
            [[ $2 == 30 || $2 == 60 ]] || fail '--fps requires 30 or 60'
            RUN_FPS=$2; FPS_EXPLICIT=true ;;
        *) fail "Unknown option: $1" ;;
    esac
    shift 2
done
[[ $SOURCE_KIND == live || $SOURCE_KIND == replay || $SOURCE_KIND == step ]] || \
    fail 'Invalid --source'
[[ $RUN_MODE == auto || $RUN_MODE == vo || $RUN_MODE == vio ]] || fail 'Invalid --mode'
[[ -n $RUN_WORKSPACE ]] || fail 'Supply --workspace or SPACEMIT_ROBOT_WORKSPACE_ROOT'
RUN_WORKSPACE=$(realpath -e -- "$RUN_WORKSPACE")
# shellcheck source=/dev/null
source "$SCRIPT_DIR/sdk_paths.sh"
spacemit_robot_sdk_paths "$RUN_WORKSPACE"
[[ $EUID == 0 ]] || fail 'Run as root for K3 DMA/DRM access'
RUN_RUNTIME="$RUN_WORKSPACE/.run/vio_session"
mkdir -p "$RUN_RUNTIME"
RUN_UNIT="robot_perception-vio-$(printf '%s' "$RUN_WORKSPACE" | sha256sum | cut -c1-12).service"
exec 9>"$RUN_RUNTIME/control.lock"
flock -n 9 || fail 'Another controller command is in progress'
state() { systemctl show "$RUN_UNIT" -p ActiveState --value 2>/dev/null || true; }
stop_session() {
    case $(state) in
        active|activating|deactivating|reloading) systemctl stop "$RUN_UNIT" ;;
    esac
}
case $RUN_ACTION in
    control|play|pause|step)
        [[ -f $RUN_RUNTIME/current-session ]] || fail 'No session'
        RUN_SESSION=$(<"$RUN_RUNTIME/current-session")
        export ROS_DOMAIN_ID
        ROS_DOMAIN_ID=$(python3 - "$RUN_SESSION/session.json" <<'PY'
import json, sys
value = json.load(open(sys.argv[1]))
if value.get('source', 'live') == 'live':
    raise SystemExit('Current session is live, not replay')
print(value['domain'])
PY
        )
        export ROS_LOCALHOST_ONLY
        ROS_LOCALHOST_ONLY=$(python3 -c \
            'import json,sys; print(json.load(open(sys.argv[1])).get("localhost_only", "0"))' \
            "$RUN_SESSION/session.json")
        runtime_environment
        flock -u 9
        if [[ $RUN_ACTION == control ]]; then
            KEYBOARD_OPTIONS=()
            if [[ ${SPACEMIT_ROBOT_REPLAY_UI:-plain} == tui ]]; then
                KEYBOARD_OPTIONS+=(--ui tui)
            else
                printf '\n逐帧回放控制 · 空格 播放/暂停 · ↓ 单帧 · → 前进5秒 · Q 返回（不停止任务）\n'
            fi
            if [[ -n ${SPACEMIT_ROBOT_REPLAY_KEYBOARD_RESULT:-} ]]; then
                KEYBOARD_OPTIONS+=(--result-file "$SPACEMIT_ROBOT_REPLAY_KEYBOARD_RESULT")
            fi
            exec python3 "$SCRIPT_DIR/replay_keyboard.py" \
                --connect-timeout-sec "${SPACEMIT_ROBOT_REPLAY_CONNECT_TIMEOUT_SEC:-120}" \
                "${KEYBOARD_OPTIONS[@]}"
        fi
        [[ $RUN_ACTION != play ]] || RUN_ACTION=resume
        exec python3 "$SCRIPT_DIR/replay_command.py" "$RUN_ACTION" ;;
esac
if [[ $RUN_ACTION == status ]]; then
    systemctl show "$RUN_UNIT" -p ActiveState -p SubState -p MainPID -p Result || true
    [[ -f $RUN_RUNTIME/current-session ]] || { echo 'No session submitted.'; exit 0; }
    RUN_SESSION=$(<"$RUN_RUNTIME/current-session")
    printf 'Session: %s\nLog: %s/launch.log\n' "$RUN_SESSION" "$RUN_SESSION"
    python3 - "$RUN_SESSION" <<'PY'
import json
from pathlib import Path
import sys
directory = Path(sys.argv[1])
if json.loads((directory / 'session.json').read_text())['record']:
    print(f'Recording: {directory}')
status = directory / 'pipeline-status.json'
for name in ('result/replay_summary.json', 'result/replay_check.json'):
    path = directory / name
    if path.is_file():
        print(path.read_text())
if status.exists():
    result = json.loads(status.read_text())
    print(json.dumps(result, indent=2))
    sys.exit(1 if result['state'].startswith('failed') else 0)
print('Pipeline status not yet written; inspect launch.log, not a readiness confirmation.')
PY
    exit $?
fi
if [[ $RUN_ACTION == stop ]]; then
    stop_session
    echo 'Stopped (or already stopped). Logs and recordings retained.'
    exit 0
fi
if [[ $SOURCE_KIND == live ]]; then
    [[ -f $RUN_PROFILE ]] || fail 'Supply --config or SPACEMIT_ROBOT_SESSION_CONFIG'
    [[ -z $SOURCE_SESSION ]] || fail 'Replay options cannot be used with live input'
else
    [[ $AGC_EXPLICIT == true ]] || RUN_AGC=off
    [[ -d $SOURCE_SESSION ]] || fail '--session must be an existing recording directory'
    [[ $RUN_RECORD == off && $RUN_AGC == off ]] || fail 'Recording/AGC options are live-only'
    [[ $FPS_EXPLICIT == false && $RUN_SLAM == off ]] || \
        fail 'Replay preserves recorded FPS/SLAM; do not override them here'
fi
RUN_DOMAIN=${ROS_DOMAIN_ID:-0}
[[ $RUN_DOMAIN =~ ^[0-9]{1,3}$ ]] || fail 'Invalid ROS_DOMAIN_ID'
(( 10#$RUN_DOMAIN <= 232 )) || fail 'ROS_DOMAIN_ID must be 0..232'
export ROS_DOMAIN_ID=$((10#$RUN_DOMAIN))
[[ -f $SPACEMIT_ROBOT_WORKSPACE_SETUP ]] || fail 'Workspace setup missing'
export ROS_SETUP_FILE
ROS_SETUP_FILE=$(realpath -e -- "${ROS_SETUP_FILE:-/opt/ros/humble/setup.bash}")
export SPACEMIT_ROBOT_WORKSPACE_SETUP
SPACEMIT_ROBOT_WORKSPACE_SETUP=$(realpath -e -- "$SPACEMIT_ROBOT_WORKSPACE_SETUP")
for RUN_TOOL in systemctl systemd-run taskset; do command -v "$RUN_TOOL" >/dev/null || \
    fail "Missing $RUN_TOOL"; done
taskset -c "${SPACEMIT_ROBOT_CPU_AFFINITY:-0-7}" true || \
    fail 'Invalid/unavailable SPACEMIT_ROBOT_CPU_AFFINITY'
RUN_SESSION="$RUN_RUNTIME/${RUN_ACTION}_$(date +%Y%m%d_%H%M%S_%N)"
if [[ $RUN_RECORD == on && $RUN_ACTION != check ]]; then
    RUN_SESSION="$RUN_WORKSPACE/recordings/recording_$(date +%Y%m%d_%H%M%S_%N)"
fi
if [[ $SOURCE_KIND == live ]]; then
python3 "$SCRIPT_DIR/vio_session_config.py" "$RUN_PROFILE" "$RUN_SESSION" --mode "$RUN_MODE" \
    --mapping "$RUN_MAPPING" --slam "$RUN_SLAM" --record "$RUN_RECORD" --fps "$RUN_FPS" \
    --domain "$ROS_DOMAIN_ID" --agc "$RUN_AGC" \
    "${DISPLAY_OPTIONS[@]}"
(
    runtime_environment
    python3 "$SCRIPT_DIR/check_vio_runtime.py" --mapping "$RUN_MAPPING"
    export SPACEMIT_ROBOT_VIO_SESSION_DIR="$RUN_SESSION"
    ros2 launch bringup vio_session_launch.py --show-args
) >"$RUN_SESSION/launch-check.log" 2>&1 || {
    cat "$RUN_SESSION/launch-check.log" >&2; fail "Launch validation failed: $RUN_SESSION";
}
else
    runtime_environment
    python3 "$SCRIPT_DIR/check_vio_runtime.py" --mapping "$RUN_MAPPING"
    python3 "$SCRIPT_DIR/check_vio_recording.py" "$SOURCE_SESSION" --allow-legacy-video-summary
    REPLAY_OPTIONS=()
    [[ $SOURCE_KIND != step ]] || REPLAY_OPTIONS+=(--paused)
    python3 "$SCRIPT_DIR/replay_session_config.py" "$RUN_SESSION" --source "$SOURCE_SESSION" \
        --profile "$RUN_PROFILE" --mode "$RUN_MODE" --mapping "$RUN_MAPPING" \
        --domain "$ROS_DOMAIN_ID" "${DISPLAY_OPTIONS[@]}" "${REPLAY_OPTIONS[@]}"
fi
python3 - "$RUN_SESSION/session.json" <<'PY'
import json, os, sys
from pathlib import Path
path = Path(sys.argv[1])
value = json.loads(path.read_text())
value['localhost_only'] = os.environ.get('ROS_LOCALHOST_ONLY', '0')
path.write_text(json.dumps(value, indent=2) + '\n')
PY
if [[ $RUN_ACTION == check ]]; then
    printf 'CHECK PASS (no hardware opened): %s\n' "$RUN_SESSION"
    exit 0
fi
if [[ $SOURCE_KIND == live ]]; then
    RUN_DEVICE=$(python3 -c \
        'import json,sys; print(json.load(open(sys.argv[1]))["camera"]["device"])' \
        "$RUN_SESSION/camera.json")
    [[ -c $RUN_DEVICE ]] || fail "Camera not connected: $RUN_DEVICE"
fi
if systemctl is-active --quiet display-manager.service; then
    fail 'Desktop owns DRM; stop the display manager explicitly before starting'
fi
case $(state) in
    active|activating|deactivating|reloading)
        [[ $RUN_ACTION == restart ]] || fail 'Already running; use restart or stop'
        stop_session ;;
esac
# Preserve exact kernel comm-name matching for existing session ownership.
# shellcheck disable=SC2009
if ps -C camera_mpp_publisher,session_replay_publisher,vio_node,mapping_node -o pid= | \
    grep '[0-9]' >/dev/null; then
    fail 'Another camera/VIO/DRM session exists; stop its own launcher first'
fi
SDK_ENVIRONMENT=()
for RUN_NAME in SPACEMIT_ROBOT_SDK_ROOT SPACEMIT_ROBOT_SDK_PREFIX SROBOTIS_ROOT \
    MPP_LIBRARY_DIR MPP_PLUGIN_DIR SPACEMIT_VSLAM_LIBRARY_DIR SPACEMIT_MAPPING_LIBRARY_DIR \
    LAS2_LIBRARY_DIR LAS2_ORT_LIBRARY_DIR LAS2_ORT_ROOT; do
    [[ -z ${!RUN_NAME:-} ]] || SDK_ENVIRONMENT+=("--setenv=$RUN_NAME=${!RUN_NAME}")
done
systemd-run --quiet --collect --unit="$RUN_UNIT" --service-type=exec \
    --property=KillSignal=SIGINT --property=KillMode=control-group \
    --property=TimeoutStopSec=60 --property=Restart=no \
    --property="WorkingDirectory=$RUN_WORKSPACE" \
    --property="StandardOutput=append:$RUN_SESSION/launch.log" --property=StandardError=inherit \
    --setenv="ROS_LOG_DIR=$RUN_SESSION/ros-log" --setenv="ROS_DOMAIN_ID=$ROS_DOMAIN_ID" \
    --setenv="ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0}" \
    --setenv="ROS_SETUP_FILE=${ROS_SETUP_FILE:-/opt/ros/humble/setup.bash}" \
    --setenv="SPACEMIT_ROBOT_WORKSPACE_SETUP=$SPACEMIT_ROBOT_WORKSPACE_SETUP" \
    --setenv="SPACEMIT_ROBOT_CPU_AFFINITY=${SPACEMIT_ROBOT_CPU_AFFINITY:-0-7}" \
    "${SDK_ENVIRONMENT[@]}" \
    /bin/bash "$RUN_SELF" _run "$RUN_WORKSPACE" "$RUN_SESSION" 9>&-
printf '%s\n' "$RUN_SESSION" >"$RUN_RUNTIME/current-session.new"
mv -- "$RUN_RUNTIME/current-session.new" "$RUN_RUNTIME/current-session"
printf 'Source=%s mode=%s (auto preserves configuration)\n' "$SOURCE_KIND" "$RUN_MODE"
[[ $SOURCE_KIND == live ]] || RUN_FPS=recorded
printf 'Launch submitted: mapping=%s slam=%s record=%s fps=%s domain=%s agc=%s\n' \
    "$RUN_MAPPING" "$RUN_SLAM" "$RUN_RECORD" "$RUN_FPS" "$ROS_DOMAIN_ID" "$RUN_AGC"
printf 'Session: %s\nLog: %s/launch.log\n' "$RUN_SESSION" "$RUN_SESSION"
[[ $RUN_RECORD == off ]] || printf 'Recording: %s\n' "$RUN_SESSION"
echo 'Submission is not readiness. Use status / launch.log; stop drains the recorder.'
