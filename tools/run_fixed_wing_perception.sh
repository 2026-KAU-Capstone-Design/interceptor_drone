#!/usr/bin/env bash
# Each stage runs in the foreground. Ctrl+C stops that terminal's stage.
set -eo pipefail
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_AUTOPILOT_DIR:-$HOME/dev/PX4-Autopilot}"
BUILD_DIR="$PX4_DIR/build/px4_sitl_default"
RUN_DIR="${SITL_RUN_DIR:-$PROJECT_DIR/runs/fixed_wing_perception}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}"
export ROS_LOCALHOST_ONLY=0
export GZ_PARTITION="${GZ_PARTITION:-interceptor_fixed_wing_perception}"
export GZ_IP=127.0.0.1
export PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash
source "$PROJECT_DIR/ros2_ws/install/setup.bash"
source "$BUILD_DIR/rootfs/gz_env.sh"
export GZ_SIM_RESOURCE_PATH="$RUN_DIR/models:$GZ_SIM_RESOURCE_PATH"
export PX4_GZ_WORLD=simple_moving_vtol_target
mkdir -p "$RUN_DIR"
cd "$PROJECT_DIR"
case "${1:-}" in
  agent) exec MicroXRCEAgent udp4 -p 8888 ;;
  gazebo)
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
    unset DISPLAY
    export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
    exec gz sim -r -s --headless-rendering "$RUN_DIR/simple_moving_vtol_target.sdf" ;;
  px4)
    mkdir -p "$RUN_DIR/px4"
    export PX4_GZ_STANDALONE=1 PX4_SIM_MODEL=gz_x500_depth PX4_SYS_AUTOSTART=4002
    exec "$BUILD_DIR/bin/px4" "$BUILD_DIR/etc" -w "$RUN_DIR/px4" -s "$BUILD_DIR/etc/init.d-posix/rcS" -i 0 -d ;;
  ros) exec ros2 launch interceptor_control fixed_wing_perception.launch.py ;;
  yolo)
    exec "$PROJECT_DIR/.venv-sitl/bin/python" "$PROJECT_DIR/tools/yolo_live_detect.py" \
      --model "$PROJECT_DIR/ros2_ws/src/interceptor_control/models/target_yolov8n_v10_standard_vtol_reinforce_best.pt" \
      --target-class 1 --conf 0.4 --smooth-alpha 0.0 \
      --ros-args -p use_sim_time:=true ;;
  depth)
    exec "$PROJECT_DIR/.venv-sitl/bin/python" "$PROJECT_DIR/tools/sitl_depth_distance.py" \
      --ros-args -p use_sim_time:=true ;;
  *) echo 'usage: bash tools/run_fixed_wing_perception.sh {agent|gazebo|px4|ros|yolo|depth}' >&2; exit 2 ;;
esac
