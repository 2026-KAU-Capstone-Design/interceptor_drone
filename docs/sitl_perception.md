# Fixed-wing perception checkpoint

Prerequisites: Ubuntu 22.04, ROS Humble, Gazebo Harmonic, PX4 v1.16.1
at `~/dev/PX4-Autopilot` with an existing `px4_sitl_default` build,
MicroXRCEAgent 2.4.3, px4_msgs release/1.16, CUDA torch 2.6.0+cu124 and
Ultralytics 8.4.37 available to Python 3.10. External dependencies are not
vendored; see `docs/version_matrix.md` and `repos/dev.repos`.

From the repository root:

```bash
python3 -m venv --system-site-packages .venv-sitl
.venv-sitl/bin/python -m pip install --ignore-installed -r requirements/sitl-perception.txt
.venv-sitl/bin/python -m pip check
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --symlink-install --packages-select interceptor_control
cd ..
```

Run each stage in its own terminal from the repository root:

```bash
bash tools/run_fixed_wing_perception.sh agent
bash tools/run_fixed_wing_perception.sh gazebo
bash tools/run_fixed_wing_perception.sh px4
bash tools/run_fixed_wing_perception.sh ros
bash tools/run_fixed_wing_perception.sh depth
bash tools/run_fixed_wing_perception.sh yolo
```

Or use `python3 tools/sitl_perception_session.py start` and later `stop`.
Manual stages stop with Ctrl+C. The manager stores PID/start-time ownership
and logs under `runs/fixed_wing_perception`; it signals only its own groups.

The wrapper creates the static `target_standard_vtol` and a runtime world
from committed sources. No manually copied PX4 world/model or previous run
directory is needed. It preserves PX4 local changes and uses a separate PX4
working directory. Venv, runtime assets, logs and backups are excluded from Git.

Sensors: x500_depth/OakD-Lite IMX214 1920x1080 rgb8 and StereoOV7251
640x480 32FC1. Depth CameraInfo is Gazebo `/camera_info`, not
`/depth_camera/camera_info`. The two sensors share a pose but have different
FOVs; depth projection uses both CameraInfo matrices. Distance is median
optical-axis surface Z, not Euclidean distance to the target origin.

The v10 model is committed and contains class 1 `fixed_wing_uav`. The wrapper
selects class 1 and zero temporal bbox smoothing so stamps describe the same
frame. The observer is fixed_wing/yaw_only, enable_flight=false.

Checkpoint communication defaults are domain 73, ROS_LOCALHOST_ONLY=0 and
XRCE port 8888. They are historical perception settings; the yaw branch must
use a separate domain and configure Agent DDS loopback explicitly.

```bash
export ROS_DOMAIN_ID=73 ROS_LOCALHOST_ONLY=0
export GZ_PARTITION=interceptor_fixed_wing_perception GZ_IP=127.0.0.1
.venv-sitl/bin/python tools/verify_fixed_wing_perception.py --duration 20 --label stationary
.venv-sitl/bin/python tools/verify_fixed_wing_perception.py --duration 20 --label moving --motion
OPENBLAS_NUM_THREADS=1 .venv-sitl/bin/python tools/check_sitl_geometry.py
```

The stationary probe must run before the moving probe for the geometry check.
Probe outputs include JPEG, JSON, depth NPZ and parameters. The mover uses
Gazebo set_pose only, at max 0.25 m/s. No RC spoofing or flight request is used.

```bash
source ros2_ws/install/setup.bash
.venv-sitl/bin/python -m unittest discover -s tests -p 'test_sitl_*.py'
```

Validated checkpoint: stationary 606/606 and moving 604/604 valid detections
and distances in 20 seconds, about 30 Hz, matching stamps (0 ms), observer
input age 16–20 ms, no command/setpoint/Offboard messages during the probes.
These are observations from the local RTX 4070 installation, not timing guarantees.
