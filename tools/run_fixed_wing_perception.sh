#!/usr/bin/env bash
# Each stage runs in the foreground. Ctrl+C stops that terminal's stage.
set -eo pipefail
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_AUTOPILOT_DIR:-$HOME/dev/PX4-Autopilot}"
BUILD_DIR="$PX4_DIR/build/px4_sitl_default"
RUN_DIR="${SITL_RUN_DIR:-$PROJECT_DIR/runs/fixed_wing_yaw}"
source "$PROJECT_DIR/tools/sitl_env.sh"
source "$BUILD_DIR/rootfs/gz_env.sh"
export GZ_SIM_RESOURCE_PATH="$RUN_DIR/models:$GZ_SIM_RESOURCE_PATH"
export PX4_GZ_WORLD=simple_moving_vtol_target
mkdir -p "$RUN_DIR"
cd "$PROJECT_DIR"
if [ "${1:-}" = agent ] || [ "${1:-}" = px4 ]; then
  python3 tools/register_sitl_process.py "$1" "$$" "$RUN_DIR"
fi
WORLD_TOPIC=/world/simple_moving_vtol_target/stats

world_running() {
  local topics
  if ! topics="$(timeout 5 gz topic -l 2>/dev/null)"; then
    echo "[gazebo] Cannot query Gazebo topics in GZ_PARTITION=$GZ_PARTITION" >&2
    return 2
  fi
  [[ "$topics" == *"$WORLD_TOPIC"* ]]
}

prepare_gazebo_world() {
    python3 tools/prepare_sitl_assets.py "$PX4_DIR" "$RUN_DIR"
    # Runtime copy preserves the tracked world and all PX4 local modifications.
    python3 - "$PROJECT_DIR" "$RUN_DIR" <<'PY'
import sys, xml.etree.ElementTree as E
from pathlib import Path
root, run = map(Path, sys.argv[1:])
t = E.parse(root/'simulation/worlds/simple_moving_vtol_target.sdf')
w = t.getroot().find('world')
w.find('include/pose').text = '8 0 1.2 0 0 3.14159265359'
w.find('wind/linear_velocity').text = '0 0 0'
t.write(run/'simple_moving_vtol_target.sdf', encoding='unicode')
PY
}

case "${1:-}" in
  agent) exec MicroXRCEAgent udp4 -p 18888 -v 4 ;;
  gazebo)
    prepare_gazebo_world
    unset DISPLAY
    export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
    exec gz sim -r -s --headless-rendering "$RUN_DIR/simple_moving_vtol_target.sdf" ;;
  gui)
    if world_running; then
      exec gz sim -g
    else
      status=$?
      if (( status == 2 )); then exit 2; fi
      echo "[gazebo] No running simple_moving_vtol_target server in GZ_PARTITION=$GZ_PARTITION" >&2
      exit 1
    fi ;;
  gazebo-gui)
    if world_running; then
      echo "[gazebo] simple_moving_vtol_target server already running in GZ_PARTITION=$GZ_PARTITION; use 'gui'" >&2
      exit 1
    else
      status=$?
      if (( status == 2 )); then exit 2; fi
    fi
    prepare_gazebo_world
    server_pid=
    gui_pid=
    cleanup_gazebo_gui() {
      trap - EXIT INT TERM
      # Each setsid child owns its own process group; never signal other Gazebo sessions.
      if [[ -n "$gui_pid" ]]; then
        kill -TERM -- "-$gui_pid" 2>/dev/null || true
        wait "$gui_pid" 2>/dev/null || true
      fi
      if [[ -n "$server_pid" ]]; then
        kill -TERM -- "-$server_pid" 2>/dev/null || true
        wait "$server_pid" 2>/dev/null || true
      fi
    }
    trap cleanup_gazebo_gui EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    setsid env -u DISPLAY __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json \
      gz sim -r -s --headless-rendering "$RUN_DIR/simple_moving_vtol_target.sdf" &
    server_pid=$!
    ready=false
    for _ in {1..40}; do
      if ! kill -0 "$server_pid" 2>/dev/null; then
        echo '[gazebo] Headless server exited before it was ready' >&2
        exit 1
      fi
      if world_running; then
        ready=true
        break
      fi
      sleep 0.5
    done
    if [[ "$ready" != true ]]; then
      echo '[gazebo] Headless server did not publish its world topic in time' >&2
      exit 1
    fi
    echo '[gazebo] Server ready; opening GUI'
    setsid gz sim -g &
    gui_pid=$!
    wait "$gui_pid" ;;
  px4)
    mkdir -p "$RUN_DIR/px4"
    export PX4_GZ_STANDALONE=1 PX4_SIM_MODEL=gz_x500_depth PX4_SYS_AUTOSTART=4002
    export PX4_UXRCE_DDS_PORT=18888
    export PX4_PARAM_UXRCE_DDS_PTCFG=1
    export PX4_PARAM_COM_OBL_RC_ACT=4 PX4_PARAM_COM_OF_LOSS_T=1.0
    export PX4_PARAM_COM_RC_IN_MODE=4 PX4_PARAM_COM_RCL_EXCEPT=4
    exec "$BUILD_DIR/bin/px4" "$BUILD_DIR/etc" -w "$RUN_DIR/px4" -s "$BUILD_DIR/etc/init.d-posix/rcS" -i 0 -d ;;
  ros) exec ros2 launch interceptor_control fixed_wing_perception.launch.py ;;
  yaw)
    if [ "${SITL_TRIAL:-observe}" != observe ]; then
      python3 tools/audit_sitl_connection.py > "$RUN_DIR/connection_prelaunch.json"
    fi
    exec ros2 launch interceptor_control fixed_wing_yaw.launch.py \
      trial:="${SITL_TRIAL:-observe}" log_path:="$RUN_DIR/${SITL_LABEL:-trial}.jsonl" ;;
  yolo)
    exec "$PROJECT_DIR/.venv-sitl/bin/python" "$PROJECT_DIR/tools/yolo_live_detect.py" \
      --model "$PROJECT_DIR/ros2_ws/src/interceptor_control/models/target_yolov8n_v10_standard_vtol_reinforce_best.pt" \
      --target-class 1 --conf 0.4 --smooth-alpha 0.0 \
      --ros-args -p use_sim_time:=true ;;
  depth)
    exec "$PROJECT_DIR/.venv-sitl/bin/python" "$PROJECT_DIR/tools/sitl_depth_distance.py" \
      --ros-args -p use_sim_time:=true ;;
  *) echo 'usage: bash tools/run_fixed_wing_perception.sh {agent|gazebo|gui|gazebo-gui|px4|ros|yaw|yolo|depth}' >&2; exit 2 ;;
esac
