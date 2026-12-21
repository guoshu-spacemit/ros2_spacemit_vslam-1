#!/usr/bin/env bash
# One restart-safe live reconstruction + FPV transmitter per workspace.
set -euo pipefail
RUN_SELF=$(realpath -e -- "${BASH_SOURCE[0]}")
SCRIPT_DIR=$(dirname -- "$RUN_SELF")
fail() { printf 'ERROR: %s\n' "$*" >&2; exit 1; }
usage() {
    cat <<'EOF'
Usage: run_reconstruction_video_transmission.sh {start|restart|stop|status|check}
       [--workspace DIR] [--config FILE]
Defaults: workspace and dependency paths are resolved from the SDK checkout
      SPACEMIT_ROBOT_VIDEO_SESSION_CONFIG=$workspace/config/reconstruction_video_transmission.json
Camera + VO/VIO + LAS2 + TSDF/ESDF + complete 1920x1080/30 FPS FPV picture.
check loads configuration/libraries and launch arguments without opening hardware.
Transient systemd service survives SSH disconnect; stop only targets this workspace.
Runtime overrides: ROS_SETUP_FILE, SPACEMIT_ROBOT_WORKSPACE_SETUP; other paths belong in JSON.
EOF
}
[[ $# -gt 0 ]] || { usage; exit 2; }
RUN_ACTION=$1
shift
[[ $RUN_ACTION != --help && $RUN_ACTION != -h ]] || { usage; exit 0; }

load_session_environment() {
    local setup_status environment_values values key value i
    export ROS_LOG_DIR="$RUN_SESSION/ros"
    mkdir -p "$ROS_LOG_DIR" || return $?
    unset LD_PRELOAD AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH
    unset LD_LIBRARY_PATH PYTHONPATH ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION
    unset MPP_PLUGIN_DIR __EGL_VENDOR_LIBRARY_FILENAMES GBM_BACKENDS_PATH
    unset LIBGL_DRIVERS_PATH GBM_BACKEND
    set +u
    # This setup file is selected by the deployment, outside the source tree.
    # shellcheck source=/dev/null
    source "${ROS_SETUP_FILE:-/opt/ros/humble/setup.bash}" || {
        setup_status=$?; set -u; return "$setup_status"
    }
    if [[ -f $RUN_WORKSPACE/setup_dependencies.bash ]]; then
        # shellcheck source=/dev/null
        source "$RUN_WORKSPACE/setup_dependencies.bash" || {
            setup_status=$?; set -u; return "$setup_status"
        }
    fi
    if [[ -n ${SPACEMIT_ROBOT_WORKSPACE_SETUP:-} ]]; then
        # This setup file is selected by the deployment, outside the source tree.
        # shellcheck source=/dev/null
        source "$SPACEMIT_ROBOT_WORKSPACE_SETUP" || {
            setup_status=$?; set -u; return "$setup_status"
        }
    elif [[ -f $RUN_WORKSPACE/install/setup.bash ]]; then
        # shellcheck source=/dev/null
        source "$RUN_WORKSPACE/install/setup.bash" || {
            setup_status=$?; set -u; return "$setup_status"
        }
    else
        # The cross-build bundle has a merged prefix, without host setup hooks.
        export AMENT_PREFIX_PATH="$RUN_WORKSPACE/install:${AMENT_PREFIX_PATH:-}"
        export LD_LIBRARY_PATH="$RUN_WORKSPACE/lib:$RUN_WORKSPACE/install/lib:${LD_LIBRARY_PATH:-}"
    fi
    set -u
    environment_values=$(python3 - "$RUN_SESSION/runtime-environment.json" <<'PY'
import json
import sys
for key, value in json.load(open(sys.argv[1], encoding='utf-8')).items():
    print(key)
    print(value)
PY
    ) || return $?
    values=()
    if [[ -n $environment_values ]]; then
        mapfile -t values <<< "$environment_values" || return $?
    fi
    for ((i=0; i<${#values[@]}; i+=2)); do
        key=${values[i]}
        value=${values[i+1]}
        if [[ $key == LD_LIBRARY_PATH ]]; then
            value="$value:${LD_LIBRARY_PATH:-}"
        fi
        export "$key=$value" || return $?
    done
    export ROS_DOMAIN_ID
    ROS_DOMAIN_ID=$(python3 - "$RUN_SESSION/session.json" <<'PY'
import json
import sys
print(json.load(open(sys.argv[1], encoding='utf-8'))['ros_domain_id'])
PY
    ) || return $?
    export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0}
}

read_options() {
    local options_text
    options_text=$(python3 - "$RUN_SESSION/launch-options.json" <<'PY'
import json
import sys
for key, value in json.load(open(sys.argv[1], encoding='utf-8')).items():
    print(f'{key}:={value}')
PY
    ) || return $?
    [[ -n $options_text ]] || { printf 'ERROR: Empty launch options snapshot\n' >&2; return 1; }
    mapfile -t LAUNCH_OPTIONS <<< "$options_text" || return $?
}

if [[ $RUN_ACTION == _run ]]; then
    [[ $# == 2 ]] || fail 'Invalid internal service arguments'
    RUN_WORKSPACE=$1
    RUN_SESSION=$2
    trap 'python3 - "$RUN_SESSION/pipeline-status.json" <<"PY"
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
    load_session_environment || exit $?
    read_options || exit $?
    SHARE=$(ros2 pkg prefix --share bringup) || exit $?
    AFFINITY=$(python3 -c \
        'import json,sys; print(json.load(open(sys.argv[1]))["cpu_affinity"])' \
        "$RUN_SESSION/session.json") || exit $?
    exec taskset -c "$AFFINITY" python3 "$SCRIPT_DIR/run_checked_launch.py" \
        --status-file "$RUN_SESSION/pipeline-status.json" \
        "$SHARE/launch/reconstruction_video_transmission_launch.py" "${LAUNCH_OPTIONS[@]}"
fi

case $RUN_ACTION in start|restart|stop|status|check) ;; *) usage; exit 2 ;; esac
# shellcheck source=/dev/null
source "$SCRIPT_DIR/sdk_paths.sh"
RUN_WORKSPACE=${SPACEMIT_ROBOT_WORKSPACE_ROOT:-$(spacemit_robot_default_workspace "$SCRIPT_DIR")}
RUN_PROFILE=${SPACEMIT_ROBOT_VIDEO_SESSION_CONFIG:-}
while (( $# )); do
    [[ $# -ge 2 ]] || fail "Missing value for $1"
    case $1 in
        --workspace) RUN_WORKSPACE=$2 ;;
        --config)
            [[ $RUN_ACTION != stop && $RUN_ACTION != status ]] || \
                fail "$RUN_ACTION takes only --workspace"
            RUN_PROFILE=$2 ;;
        *) fail "Unknown option: $1" ;;
    esac
    shift 2
done
RUN_WORKSPACE=$(realpath -e -- "$RUN_WORKSPACE")
spacemit_robot_sdk_paths "$RUN_WORKSPACE"
RUN_PROFILE=${RUN_PROFILE:-$RUN_WORKSPACE/config/reconstruction_video_transmission.json}
[[ $EUID == 0 ]] || fail 'Run as root for K3 DMA/DRM access'
RUN_RUNTIME="$RUN_WORKSPACE/.run/reconstruction_video_transmission"
mkdir -p "$RUN_RUNTIME"
RUN_UNIT="robot_perception-fpv-$(printf '%s' "$RUN_WORKSPACE" | sha256sum | cut -c1-12).service"
exec 9>"$RUN_RUNTIME/control.lock"
flock -n 9 || fail 'Another controller command is in progress'
state() { systemctl show "$RUN_UNIT" -p ActiveState --value 2>/dev/null || true; }
stop_session() {
    case $(state) in
        active|activating|deactivating|reloading) systemctl stop "$RUN_UNIT" ;;
    esac
}
if [[ $RUN_ACTION == stop ]]; then
    stop_session
    echo 'Stopped (or already stopped). Session logs retained.'
    exit 0
fi
if [[ $RUN_ACTION == status ]]; then
    systemctl show "$RUN_UNIT" -p ActiveState -p SubState -p MainPID -p Result || true
    [[ -f $RUN_RUNTIME/current-session ]] || { echo 'No session submitted.'; exit 0; }
    RUN_SESSION=$(<"$RUN_RUNTIME/current-session")
    printf 'Session: %s\nLog: %s/launch.log\n' "$RUN_SESSION" "$RUN_SESSION"
    python3 - "$RUN_SESSION/pipeline-status.json" <<'PY'
import json
from pathlib import Path
import sys
path = Path(sys.argv[1])
if path.exists():
    status = json.loads(path.read_text())
    print(json.dumps(status, indent=2))
    sys.exit(1 if status['state'] == 'failed' else 0)
print('Supervisor status not yet written; inspect launch.log.')
PY
    exit $?
fi
for RUN_TOOL in systemctl systemd-run taskset python3; do
    command -v "$RUN_TOOL" >/dev/null || fail "Missing $RUN_TOOL"
done
[[ -f $RUN_PROFILE ]] || fail "Deployment profile missing: $RUN_PROFILE"
[[ -f $SPACEMIT_ROBOT_WORKSPACE_SETUP ]] || fail 'SDK setup file missing'
export ROS_SETUP_FILE
ROS_SETUP_FILE=$(realpath -e -- "${ROS_SETUP_FILE:-/opt/ros/humble/setup.bash}")
if [[ -n ${SPACEMIT_ROBOT_WORKSPACE_SETUP:-} ]]; then
    export SPACEMIT_ROBOT_WORKSPACE_SETUP
    SPACEMIT_ROBOT_WORKSPACE_SETUP=$(realpath -e -- "$SPACEMIT_ROBOT_WORKSPACE_SETUP")
fi
RUN_SESSION="$RUN_RUNTIME/${RUN_ACTION}_$(date +%Y%m%d_%H%M%S_%N)"
python3 "$SCRIPT_DIR/reconstruction_video_config.py" "$RUN_PROFILE" "$RUN_SESSION"
(
    load_session_environment || exit $?
    read_options || exit $?
    SHARE=$(ros2 pkg prefix --share bringup) || exit $?
    python3 "$SCRIPT_DIR/reconstruction_video_config.py" "$RUN_PROFILE" "$RUN_SESSION" \
        --validate-arguments "$SHARE/launch/reconstruction_video_transmission_launch.py" \
        "$SHARE/launch/vio_las2_mapping_launch.py" || exit $?
    ros2 launch bringup reconstruction_video_transmission_launch.py \
        "${LAUNCH_OPTIONS[@]}" --show-args >"$RUN_SESSION/launch-arguments-help.txt" || exit $?
    python3 - "$RUN_SESSION/session.json" "$RUN_SESSION/camera.json" \
        "$RUN_SESSION/launch-options.json" <<'PY' || exit $?
import json
import sys
with open(sys.argv[1], encoding='utf-8') as stream:
    session = json.load(stream)
with open(sys.argv[2], encoding='utf-8') as stream:
    camera = json.load(stream)
with open(sys.argv[3], encoding='utf-8') as stream:
    options = json.load(stream)
print(f'Resolved camera: {options["camera_config_file"]} '
      f'({camera["camera"]["fps"]} FPS, {camera["timestamp"]["source"]})')
print(f'Resolved calibration source: {session["resources"]["calibration_file"]}')
print(f'Resolved odometry: {session["odometry_mode"]}; use_imu={options["use_imu"]}; '
      f'display-only IMU={options["display_gravity_imu_topic"] or "disabled"}')
print(f'Resolved model: {options["model_path"]}')
print(f'Resolved FPV config: {options["video_config_file"]}')
PY
    VIDEO_CONFIG=$(python3 -c \
        'import json,sys; print(json.load(open(sys.argv[1]))["video_config_file"])' \
        "$RUN_SESSION/launch-options.json") || exit $?
    ros2 run video_transmission video_transmission_node --ros-args \
        -p "config_file:=$VIDEO_CONFIG" -p check_config_only:=true || exit $?
    AFFINITY=$(python3 -c \
        'import json,sys; print(json.load(open(sys.argv[1]))["cpu_affinity"])' \
        "$RUN_SESSION/session.json") || exit $?
    taskset -c "$AFFINITY" true || exit $?
    python3 "$SCRIPT_DIR/reconstruction_video_config.py" "$RUN_PROFILE" "$RUN_SESSION" \
        --network-check || exit $?
) >"$RUN_SESSION/launch-check.log" 2>&1 || {
    cat "$RUN_SESSION/launch-check.log" >&2
    fail "Preflight failed: $RUN_SESSION"
}
if [[ $RUN_ACTION == check ]]; then
    printf 'CHECK PASS (no camera, renderer, encoder or link started): %s\n' "$RUN_SESSION"
    exit 0
fi
RUN_DEVICE=$(python3 -c \
    'import json,sys; print(json.load(open(sys.argv[1]))["camera"]["device"])' \
    "$RUN_SESSION/camera.json")
[[ -c $RUN_DEVICE ]] || fail "Camera not connected: $RUN_DEVICE"
HEADLESS=$(python3 -c \
    'import json,sys; print(json.load(open(sys.argv[1]))["headless_render"])' \
    "$RUN_SESSION/session.json")
if [[ $HEADLESS == False ]] && systemctl is-active --quiet display-manager.service; then
    fail 'Desktop owns DRM; stop the display manager explicitly for local DRM display'
fi
case $(state) in
    active|activating|deactivating|reloading)
        [[ $RUN_ACTION == restart ]] || fail 'Already running; use restart or stop'
        stop_session ;;
esac
# Stop only our own unit. Other complete ROBOT/camera sessions still conflict.
# Preserve exact kernel comm-name matching for existing session ownership.
# shellcheck disable=SC2009
if ps -e -o comm= | \
    grep -E '^(camera_mpp_publ|vio_node|las2_node|mapping_node|video_trans)$' >/dev/null; then
    fail 'Another camera/VIO/LAS2/render/FPV session exists; stop its own launcher first'
fi
PRIVATE_MPP_IPC=$(python3 -c \
    'import json,sys; print(json.load(open(sys.argv[1]))["private_mpp_ipc"])' \
    "$RUN_SESSION/session.json")
# Preserve exact kernel comm-name matching for existing session ownership.
# shellcheck disable=SC2009
if [[ $PRIVATE_MPP_IPC == False ]] && ps -e -o comm= | grep -E '^(fpv_sky|go2_fpv)' >/dev/null; then
    fail 'External FPV session exists; enable private_mpp_ipc or stop its own launcher'
fi
# IPC isolation cannot make two users of the same UVC capture node safe.
python3 - "$RUN_DEVICE" <<'PY'
import os
from pathlib import Path
import stat
import sys
device = os.stat(sys.argv[1]).st_rdev
owners = []
for process in Path('/proc').iterdir():
    if not process.name.isdigit():
        continue
    try:
        descriptors = list((process / 'fd').iterdir())
    except OSError:
        continue
    for descriptor in descriptors:
        try:
            info = descriptor.stat()
            if stat.S_ISCHR(info.st_mode) and info.st_rdev == device:
                owners.append(f'{process.name} {(process / "comm").read_text().strip()}')
                break
        except OSError:
            continue
if owners:
    raise SystemExit(f'Camera already open by {", ".join(owners)}; stop its owning session first')
PY
python3 "$SCRIPT_DIR/reconstruction_video_config.py" "$RUN_PROFILE" "$RUN_SESSION" \
    --network-configure
IPC_PROPERTIES=()
if [[ $PRIVATE_MPP_IPC == True ]]; then
    IPC_PROPERTIES=(--property=PrivateTmp=yes --property=PrivateIPC=yes
        "--property=TemporaryFileSystem=/dev/shm:rw,nosuid,nodev,mode=1777,size=256M")
fi
SERVICE_HOME=$(python3 -c 'import os,pwd; print(pwd.getpwuid(os.geteuid()).pw_dir)')
systemd-run --quiet --collect --unit="$RUN_UNIT" --service-type=exec \
    "${IPC_PROPERTIES[@]}" \
    --property=KillSignal=SIGINT --property=KillMode=control-group \
    --property=TimeoutStopSec=60 --property=Restart=no \
    --property="WorkingDirectory=$RUN_WORKSPACE" \
    --property="StandardOutput=append:$RUN_SESSION/launch.log" --property=StandardError=inherit \
    --setenv="HOME=$SERVICE_HOME" \
    --setenv="ROS_LOG_DIR=$RUN_SESSION/ros" --setenv="ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0}" \
    --setenv="ROS_SETUP_FILE=$ROS_SETUP_FILE" \
    --setenv="SPACEMIT_ROBOT_WORKSPACE_SETUP=${SPACEMIT_ROBOT_WORKSPACE_SETUP:-}" \
    /bin/bash "$RUN_SELF" _run "$RUN_WORKSPACE" "$RUN_SESSION" 9>&-
printf '%s\n' "$RUN_SESSION" >"$RUN_RUNTIME/current-session.new"
mv -- "$RUN_RUNTIME/current-session.new" "$RUN_RUNTIME/current-session"
printf '%s\nSession: %s\nLog: %s/launch.log\n' \
    'Launch submitted: complete 1920x1080/30 FPS render → FPV' \
    "$RUN_SESSION" "$RUN_SESSION"
echo 'Submission is not hardware readiness. Use status and launch.log;' \
    'stop sends SIGINT to all children.'
