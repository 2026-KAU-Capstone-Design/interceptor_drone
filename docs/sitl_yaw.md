# Local fixed-wing yaw SITL trial

Perception checkpoint: `f855cc0` on `sim/fixed-wing-perception`.
The yaw branch preserves the four user backups, CUDA torch and the external
PX4 checkout. No RC messages are fabricated. Normal `intercept` still defaults
to the original RC/SB gate; `mission_start_source=sitl` is accepted only by the
separate `sitl_yaw` executable.

## Environment and build

Use the prerequisites and venv installation in `docs/sitl_perception.md`.
Then from the repository root:

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --symlink-install --packages-select interceptor_control
cd ..
source tools/sitl_env.sh
```

Dedicated ROS domain **81**, `ROS_LOCALHOST_ONLY=1`, FastDDS UDP loopback
transport, Gazebo partition `interceptor_fixed_wing_yaw`, XRCE port **18888**.
PX4 startup uses `UXRCE_DDS_PTCFG=1` as well as domain 81. Environment variables
alone do not constrain Agent participant configuration: PX4's participant XML
overwrites the Agent default transport settings. Verify with:

```bash
.venv-sitl/bin/python tools/audit_sitl_connection.py
```

The installed Agent 2.4.3 still binds XRCE to **0.0.0.0:18888**. DDS unicast
locators are loopback and the active XRCE client must be the owned local PX4
PID connected from 127.0.0.1 to 127.0.0.1:18888. This is not a claim that the
XRCE listening socket is protected from external UDP. `connection.json`
records PID/start-time ownership, addresses, domain, participant mode and time
sync. Agent 2.4.3 prints the client port in network byte order; the audit
normalizes it and matches the actual `ss` socket. Flight validation waits for
the XRCE session and time sync, then checks fresh PX4 inputs before start.

## Start and stop

Each command below runs in a separate terminal from the repository root:

```bash
bash tools/run_fixed_wing_perception.sh agent
bash tools/run_fixed_wing_perception.sh gazebo
bash tools/run_fixed_wing_perception.sh px4
bash tools/run_fixed_wing_perception.sh depth
bash tools/run_fixed_wing_perception.sh yolo
bash tools/run_fixed_wing_perception.sh yaw   # default observe, cannot fly
```

Select exactly one controller terminal (`ros` observer OR `yaw`). To select
a flight trial explicitly, replace the last command with one of:

```bash
SITL_TRIAL=hover SITL_LABEL=manual_hover bash tools/run_fixed_wing_perception.sh yaw
SITL_TRIAL=yaw SITL_LABEL=manual_yaw bash tools/run_fixed_wing_perception.sh yaw
```

Selection alone emits no flight output. After READY and local connection checks,
use another terminal:

```bash
source tools/sitl_env.sh
timeout 8 ros2 topic pub --once /sitl/start std_msgs/msg/Bool '{data: true}'
timeout 8 ros2 topic pub --once /sitl/stop std_msgs/msg/Bool '{data: true}'
```

Observe mode rejects start. Stop before start is latched with no flight
messages. Stop while controlling healthy Offboard freezes yaw and sends one
LAND request. After AUTO_LAND handover no more Offboard or setpoints are sent.
COMPLETE requires fresh VehicleLandDetected.landed and disarmed VehicleStatus.
Other-mode takeover never triggers an Offboard re-entry or late LAND command.
Ctrl+C stops outputs; use `/sitl/stop` and wait for LANDED_DISARMED before normal
process cleanup. Stopping a process is not proof of landing.

Manual terminals stop with Ctrl+C after landing. For managed execution:

```bash
python3 tools/sitl_perception_session.py start
python3 tools/sitl_perception_session.py stop
```

The manager starts the observer by default and rejects duplicate observer/yaw
controllers. It records process ownership and signals only its own groups.
Foreground Agent/PX4 wrappers also register PID/start-time in
`manual_processes.json` so the same connection audit works without the manager.
Those manual records are used for audit only; they never authorize group killing.

## Trial control and failure flow

WAITING -> PRESTREAM (3s) -> TAKEOFF -> HOVER (3s) -> YAW (12s)
-> LAND_REQUEST -> LAND_MONITOR -> COMPLETE. Hover-only skips YAW.

| Setting | Value |
|---|---|
| Relative takeoff height | 1.5 m |
| Fixed target | x=8 m, z=1.2 m, yaw=pi |
| XYZ setpoint | start XY, start Z minus 1.5 m; unchanged during yaw |
| Yaw control | K=1/s times atan(dx/fx), integrated yaw-angle setpoint |
| Yaw rate command limit | 0.12 rad/s |
| Deadband | 4 pixels |
| XY / altitude envelope in hover and yaw | 0.6 m / 0.35 m |
| Takeoff deadline | 15 s |
| Target loss grace | 0.4 s wall time |
| Pair capture age / RGB-depth sync | <=150 ms / <=20 ms |
| LAND confirmation / landing observation | 2 s / 30 s |

The original yaw_only path used velocity setpoints with XYZ position NaNs;
zero velocity did not explicitly hold position. This trial sends finite XYZ
position and yaw angle, velocity/acceleration/yawspeed NaNs, and Offboard
position=true. It never commands forward approach. Image right means positive
NED yaw; both left and right corrections were observed in the trials.

Target loss, invalid distance or delayed pair: stop yaw updates, keep XYZ,
then request LAND once after the grace period if still owning healthy Offboard.
PX4 stale position/odometry/status, failsafe, position-frame reset or mode
takeover: latch output stop and observe PX4 without reclaiming control.
Timers/deadlines and receipt watchdogs use monotonic/steady time; capture age
uses simulation time. Clock reset or lack of simulation progress latches output
stop. PX4's runtime-only COM_OBL_RC_ACT=4 and COM_OF_LOSS_T=1 select LAND on
Offboard loss; a paused simulator cannot complete landing until it resumes.

## Automated local validation

Start the managed observer stack, then run a unique label per case:

```bash
source tools/sitl_env.sh
.venv-sitl/bin/python tools/validate_sitl_yaw.py --trial observe --label observe_new
.venv-sitl/bin/python tools/validate_sitl_yaw.py --trial hover --label hover_new --target-y 0
.venv-sitl/bin/python tools/validate_sitl_yaw.py --trial yaw --label static_new --target-y .5
.venv-sitl/bin/python tools/validate_sitl_yaw.py --trial yaw --label moving_new --target-y .3 --moving
.venv-sitl/bin/python tools/validate_sitl_yaw.py --trial yaw --label stop_new --target-y -.5 --abort-after 3
.venv-sitl/bin/python tools/validate_sitl_yaw.py --trial yaw --label loss_new --target-y .4 --drop-after 3
```

Restart the managed stack between flight cases, after confirmed landing and
disarm, to restore the same scene and PX4 initial mode. After landing PX4 can
return to a disarmed Offboard navigation state with preflight=false; the
controller deliberately does not send pre-start commands to change that mode.
The validator replaces the observer with one selected trial controller, checks
the local session, waits for readiness and tests silence before requesting start.

Outputs under `runs/fixed_wing_yaw`: per-case JSONL controller telemetry,
independent `*_messages.json`, `*_result.json`, airborne JPEGs, PX4 ULog,
Agent/Gazebo/ROS/YOLO/depth logs, connection and process records. Results and
runtime assets are ignored by Git. Labels cannot overwrite existing trials.

```bash
source tools/sitl_env.sh
.venv-sitl/bin/python -m unittest discover -s tests -p 'test_sitl_*.py'
.venv-sitl/bin/python -m unittest discover -s tests -p test_rc_start_unchanged.py
.venv-sitl/bin/python tools/summarize_sitl_yaw.py
```

The guard unit tests use a separate domain 82 context and mocked publishers.
Simulator pause/reset and pilot takeover are covered at unit level; they do
not establish real flight behavior under those failures.

## Recorded local results (2026-12-05)

| Case | Outcome | Maximum XY error | Maximum altitude error |
|---|---|---|---|
| observe_01 | start rejected; zero flight outputs | n/a | n/a |
| hover_01 | takeoff, hover, LAND, landed/disarmed | 0.0215 m | 0.0980 m |
| static_01 | yaw alignment, LAND, landed/disarmed | 0.0384 m | 0.0767 m |
| moving_01 | moving yaw tracking, LAND, landed/disarmed | 0.0385 m | 0.0895 m |
| stop_01 | explicit stop after 3s yaw, LAND, landed/disarmed | 0.0281 m | 0.0969 m |
| loss_01 | target moved outside view, LAND, landed/disarmed | 0.0360 m | 0.0836 m |

Static first-second mean absolute horizontal error 55.31 px, final-three-second
mean 3.21 px (RMS 3.31 px). Actual yaw changed -0.05586 rad. Moving trial full
yaw-phase RMS 26.20 px, maximum 46.5 px; final-three-second RMS 16.25 px.
Both normal trials had valid target input throughout hover/yaw. All flight
cases had exactly one publisher per control topic, accepted Offboard/ARM/LAND
ACKs, no output before explicit start, and no additional output after completion.
All setpoints used constant finite XYZ positions, with velocity axes NaN.

For new label names, pass `--static-label static_new --moving-label moving_new`
to the summary tool. Generated measurements/images are intentionally not committed.

Fixes established during this work: missing Agent-side localhost participant
configuration (PTCFG=1); network-byte-order ports in Agent logs; waiting for
XRCE/time-sync readiness rather than treating an open UDP socket as readiness.
After each confirmed landing a fresh SITL scene was used for repeatable cases.

Independent live clock pause/reset, input-delay injection and pilot takeover
were not flown. They are covered by guard tests or the shared freshness gate;
they remain separate future failure-injection experiments.
