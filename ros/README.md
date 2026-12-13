# ROS 2 side

A colcon workspace (`ros/src/`), built and run inside the pixi environment (which sets
`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` and `ROS_DISTRO=jazzy`). `ros/` carries a
`.gdignore`, so Godot never scans the workspace or its build output.

```sh
pixi run ros-build                   # colcon build into ros/{build,install,log}
pixi run sim                         # all bridges + robot_state_publisher
pixi run sim-gui                     # + RViz2 + sensor dashboard
pixi run plots                       # sensor dashboard on its own
pixi run record                      # record 60 s of sim time to recordings/ (see below)
pixi run check                       # check the newest recording (see below)
pixi run actuator-test               # scripted ActuatorCommand profile (--profile surfaces|static_fire)
pixi run sim lidar:=false sensor_qos:=best_effort   # extra args go to ros2 launch
pixi run sim --show-args
```

The run tasks go through `ros/ws.sh`, which sources `ros/install/setup.bash` and builds the
workspace first if it has never been built. Python packages are symlink-installed, so
edits to nodes take effect immediately; run `pixi run ros-build` after changing messages,
`package.xml`, `setup.py` (new executables) or launch files' install rules. `pixi run ros-clean`
removes the build trees. In `pixi shell`, `source ros/install/setup.bash` to use `ros2 run` /
`ros2 launch` directly.

Godot can be started before or after: each bridge discovers running games via
the shared-memory registry and follows streams as they appear and disappear.
Ctrl-C stops everything.

## Packages

| Package | Type | Contents |
|---|---|---|
| `rocket_common` | ament_python | `vehicle` (actuator layout and names), `geo` (WGS-84 ↔ ENU at the site) |
| `rocket_interfaces` | ament_cmake | `ActuatorCommand`, `ActuatorState`, `MissionStatus` messages; `FlyMission` action |
| `rocket_description` | ament_cmake | `urdf/rocket_lander.urdf` |
| `godot_bridge` | ament_python | shared-memory ⇄ ROS bridges and the Python halves of the IPC ABI |
| `rocket_bringup` | ament_cmake | `launch/sim.launch.py`, `config/site.yaml` (LZ-1: map-frame origin) |
| `rocket_sim_tools` | ament_python | sensor dashboard, recorder, recording checks |
| `rocket_perception` | ament_python | (M5) ArUco landing-pad detection |
| `rocket_estimation` | ament_python | (M3/M5) truth oracle, then error-state Kalman filter |
| `rocket_estimation` | ament_python | `estimator` (M5: ESKF → `/odometry/filtered`), `replay` (filter over a recording vs truth) |
| `rocket_guidance` | ament_python | `hop` (M3), `mission` (M4: `FlyMission` server), shared guidance `laws` |
| `rocket_control` | ament_python | `controller`: GuidanceCommand → ActuatorCommand (gimbal, RCS, throttle) |

`rocket_perception` and `rocket_estimation` are empty scaffolds until M5. `ActuatorCommand` is the M1
contract (engines, centre gimbal, grid fins, RCS, legs; array order follows the URDF);
`FlyMission` takes a target latitude/longitude/altitude plus tolerance and reports
target miss, landing error and touchdown speed/tilt.

## Launch arguments (`rocket_bringup/launch/sim.launch.py`)

| Argument | Default | Effect |
|---|---|---|
| `camera`, `lidar`, `imu`, `clock`, `tf` | `true` | enable each bridge |
| `robot_state_publisher` | `true` | publish the URDF's TF from `/joint_states` |
| `channel` | `true` | channel bridge: `/joint_states`, `/actuator_state` from Godot, `/actuator_command` to Godot |
| `truth_tf` | `true` | broadcast ground truth as `map → base_link` (off once an estimator publishes it) |
| `tf_direction` | `godot_to_ros` | TF bridge direction (`both` / `ros_to_godot` feed `TfSubscriberROS` nodes) |
| `rviz` | `false` | start RViz2 |
| `plots` | `false` | open the sensor dashboard |
| `plot_window` | `10.0` | seconds of history in the dashboard's time plots |
| `sensor_qos` | `reliable` | `reliable` or `best_effort` for camera, LiDAR, IMU |
| `clock_poll_hz` | `100.0` | `/clock` bridge polling rate |
| `tf_publish_hz` | `30.0` | Godot→ROS TF polling rate |
| `urdf` | `rocket_description/urdf/rocket_lander.urdf` | URDF/xacro for `robot_state_publisher` |
| `shm_dir` | `/dev/shm` | shared-memory directory |

## Executables

| `ros2 run …` | Publishes |
|---|---|
| `godot_bridge camera_bridge` | `sensor_msgs/Image` (rgb8) + `CameraInfo` (`<namespace>/camera_info`, ideal pinhole from the Godot FOV) per `CameraSensorROS`, stamped with the sim time of the rendered physics state |
| `godot_bridge lidar_bridge` | `sensor_msgs/PointCloud2` per `LiDARSensorROS` (hits only) |
| `godot_bridge imu_bridge` | `sensor_msgs/Imu` per `IMUSensorROS`: every sample from the ring, stamped with its own simulation time, diagonal covariances from the sensor's noise settings (invalid samples skipped, overruns logged) |
| `godot_bridge clock_bridge` | `/clock` from `GodotClockSource` (advances only while the game runs) |
| `godot_bridge channel_bridge` | Godot channels by schema: `/joint_states` (JointState), `/actuator_state` (ActuatorState), `/gnss/primary/fix`, `/gnss/secondary/fix` (NavSatFix), `/gnss/primary/vel` (TwistWithCovarianceStamped, ENU), `/baro/pressure` (FluidPressure), `/radar_altimeter/range`, `/rangefinder/down_a|b/range` (Range), `/ground_truth/odom` (Odometry + TF); `/actuator_command` (ActuatorCommand) → Godot `actuator_command` channel |
| `godot_bridge tf_bridge` | Godot TF → `/tf` / `/tf_static`; ROS `/tf` + `/tf_static` → `tf_ros` block for `TfSubscriberROS` |
| `rocket_sim_tools record` | — (writes recordings/<timestamp>/; drives Godot's TruthRecorder) |
| `rocket_sim_tools dashboard` | — (GUI; subscribes to every Imu / Image / PointCloud2 topic and `/clock`) |
| `rocket_sim_tools check` | — (checks a recording; see below) |
| `rocket_sim_tools make_pad` | — (`pixi run make-pad`: pad ArUco textures + `maps/landing_pad/pad_layout.json`) |
| `rocket_sim_tools actuator_test` | `/actuator_command`: scripted profile, then stops (tests the timeout too) |

`godot_bridge/ipc_registry.py` and `godot_bridge/tf_shm.py` are the Python halves of the
ABI in `src/common/`. Every executable has `--help`, and accepts (ignores) `--ros-args`.

All nodes and the launched ROS nodes use `use_sim_time`; any other ROS node
(e.g. a separately started RViz) needs `use_sim_time:=true` to follow Godot.

Actuator loop: a controller publishes `rocket_interfaces/ActuatorCommand` on
`/actuator_command` → `channel_bridge` → `RocketActuators` in the rocket scene, which
models the actuators (engine start/shutdown, rate-limited joints, RCS PWM, command
timeout) and feeds RocketPhysics. Godot publishes the achieved joint angles on
`/joint_states` (→ `robot_state_publisher` → `/tf`) and the engine/valve/tank state on
`/actuator_state`. `pixi run actuator-test` plays scripted commands.

## Sensor dashboard

`rocket_sim_tools dashboard` is a pyqtgraph window that finds sensor topics by
message type every second, so any sensor added to the scene shows up without
configuration:

- **IMU**: one row per topic with linear acceleration, angular velocity and
  roll/pitch/yaw (from the quaternion) against message stamp time.
- **Cameras**: live tile per `Image` topic (rgb8, bgr8, rgba8, bgra8, mono8)
  with resolution and frame rate.
- **LiDAR**: top-down scatter (ROS x forward, y left, coloured by z) and points
  per scan.
- **Clock**: simulation time and real-time factor against wall time.

Each panel shows the measured receive rate. Subscriptions are best effort, so
they match reliable and best-effort publishers. Only the visible tab is redrawn;
**Pause** freezes the display, **Window** shortens the time span. Options:
`--window`, `--refresh-hz`, `--max-points` (LiDAR points drawn per scan).

## Recording a run

```sh
pixi run sim                         # terminal 1: bridges
pixi run record                      # terminal 2: then press Play in Godot
pixi run record --duration 120 --label hover   # options: --frame-every, --scan-every, --max-wall
```

Recording starts with the first `/clock` message and stops after `--duration`
seconds of simulation time (Ctrl-C stops early and keeps what was recorded).
Every topic is subscribed with its publisher's reliability/durability, so nothing
is dropped by a QoS mismatch. Output in `recordings/<timestamp>[-label]/`:

| File | Content |
|---|---|
| `meta.json` | args, git commit, topics with QoS, publishers, counts and stamp spans, IPC registry snapshot |
| `clock.csv` | every `/clock` message (`recv_ns` = CLOCK_MONOTONIC at reception, `sim_ns`) |
| `imu/<topic>.csv` | every IMU sample: stamp, quaternion, angular velocity, acceleration |
| `camera/<topic>.csv`, `camera/<topic>/*.png` | per-frame size, channel means, black/saturated fraction, edge energy, data hash (frozen-frame detection); one PNG per `--frame-every` s |
| `lidar/<topic>.csv`, `lidar/<topic>.npz` | per-scan point count, range min/max/mean, centroid, bounding box; scan snapshots |
| `tf.csv`, `joint_states.csv` | every transform and joint state |
| `godot_truth.csv`, `godot_meta.json` | ground truth from Godot (below) |

`addons/ros2godot/truth_recorder.gd` (`TruthRecorder` node in `world.tscn`, target
= Rocket) is idle until the recorder writes `/dev/shm/ros2godot_record.json`. It
then logs every physics tick: the rocket's global position, orientation,
world-frame linear/angular velocity and numeric telemetry, the global pose of
every sensor node and the local rotation of every `TfFrame` joint node.
`godot_meta.json` holds sensor settings, mounting transforms and physics settings.
Its `sim_ns` uses the same time base as `/clock`, so it joins with the ROS stamps.

## Checking a recording

```sh
pixi run check                              # every check, newest recording
pixi run check imu                          # IMU only
pixi run check cameras recordings/<run>
pixi run check imu --imu a b --no-plots
```

Reports (`imu_report.txt`, `cameras_report.txt`) and IMU figures go to `<run>/check/`;
the exit status is 1 if anything fails.

**IMU** (recordings from IMU algorithm v3 onwards; older ones are rejected): delivery rate
and stamp error; a replica of the C++ algorithm run on the ground truth, which must match
within the injected noise (the pass/fail criterion); gyro and accelerometer vs. the physics
engine's angular velocity and specific force; rest bias; error vs. distance from the origin;
rigid-body agreement between IMUs.

**Cameras**: `frame_id` connected to `base_link` in `/tf_static` and matching the Godot
camera's mounting (position, view = optical z, right = x, down = y); `CameraInfo` with the
expected pinhole intrinsics; frame rate and stamps on the physics-tick grid; repeated frames
in motion only for featureless views. Also reports Godot's render frame rate and the run's
real-time factor.

**Actuators** (`pixi run check actuators`, record while `pixi run actuator-test` runs):
joint limits and URDF rate limits; a rate-limited replica of every commanded joint must
match `/joint_states` (best command latency reported); Godot's ground-truth joint node
rotations, read about the URDF axis, must equal `/joint_states` (catches axis/sign
errors); engines never thrust while OFF, ignition bookkeeping, measured ignition delay,
spool-up and tail-off; RCS duty vs command; command timeout engaged. Figure:
`<run>/check/actuators_joints.png`.

**Sensors** (`pixi run check sensors`, any recording made with the M2 scene): Godot's
GeoReference equals `site.yaml`; `/ground_truth/odom` equals the truth log (exercises
the Godot → ENU conversion); GNSS fix error in ENU (bias and scatter vs. the configured
noise) and velocity; barometric altitude vs. true height above mean sea level; range
sensors vs. the true distance to the pad / ground along the beam. Limits: 3× the
configured 1-sigma (6× for drifting biases).

## Site and frames

`map` is East-North-Up at the landing-pad centre (slab surface), anchored to WGS-84 by
`rocket_bringup/config/site.yaml` and the matching `GeoReference` node in Godot (LZ-1,
Cape Canaveral). `rocket_common.geo.LocalFrame` converts latitude/longitude/height ↔ ENU
exactly (WGS-84 ellipsoid), so FlyMission targets map correctly anywhere in the envelope.

## Flight software (M3: hop)

```sh
pixi run sim                         # terminal 1, then press Play in Godot
pixi run hop                         # terminal 2: 100 m hop and hoverslam landing
pixi run hop apex_height_m:=300
```

`rocket_bringup/launch/hop.launch.py` starts two nodes; both fly on ground truth
(`/ground_truth/odom`) until the estimator exists:

- `rocket_guidance hop` (50 Hz) publishes `rocket_interfaces/GuidanceCommand` on
  `/guidance/command` and `MissionStatus` on `/mission/status`: ascent at a constant
  thrust-to-weight, cut-off when the speed coasts exactly to the apex, RCS-held coast,
  and a single-engine hoverslam. Ignition is predicted by integrating the fall through
  the engine's start-up transient; the burn flies constant-deceleration-to-go to a
  1.5 m/s touchdown. Horizontal position is held over the pad. Logs each phase and the
  touchdown result, then exits (status 0 on success).
- `rocket_control controller` (100 Hz) turns the commanded specific force into thrust
  pointing (centre-engine gimbal for pitch/yaw, RCS for roll and beyond the gimbal's
  authority) and throttle (mass from `/actuator_state` propellant, ambient-pressure loss),
  publishing `/actuator_command`. Without fresh guidance it stops commanding and the
  actuator timeout shuts the engines off.

The logic is ROS-free (`rocket_control.attitude_control`, `rocket_guidance.hop`); it is
flown in closed loop only in Godot, by the flight tests (`pixi run test-sim hop`, cases in
`tests/flight/hop.json`: wind, rotated start, 300 m, weaker or late engines). The
vehicle's nominal physical model is `rocket_common.vehicle` (mirror of rocket_physics.gd
and rocket_actuators.gd defaults).

## Flight software (M4: full mission)

```sh
pixi run sim                         # terminal 1, then press Play in Godot
pixi run mission                     # terminal 2: FlyMission action server + controller
# terminal 3: 150 m east of the pad, vehicle origin 300 m above it (ellipsoidal height 274 m)
bash ros/ws.sh ros2 action send_goal --feedback /fly_mission rocket_interfaces/action/FlyMission \
  "{target_latitude_deg: 28.4857120, target_longitude_deg: -80.5414312, target_altitude_m: 274.0, tolerance_m: 25.0}"
```

The target altitude is the WGS-84 height of the vehicle origin (`base_link`, 13.49 m above
the feet) at the apex; the pad surface is at -26 m. Goals more than 200 m from the pad or
with the apex outside 250-600 m above it are rejected (the server logs why), as is a goal
while another is flying. Flight: one ascent burn at minimum throttle that puts the apex
on the target, a boostback burn towards the pad, an engine-first fall with the grid fins
damping, and a retrograde landing burn (3 of the 4 ignitions). Cancelling a goal in
flight does not stop the vehicle in the air: it gives up the target, flies home and
lands, and the goal ends as canceled after touchdown. Progress is on `/mission/status`
and in the action feedback; the result carries target miss, landing error, touchdown
speed and tilt, propellant left. `pixi run test-py` flies the same code against the
6-DOF model (`rocket_guidance/test/test_mission.py`). With `pixi run record` running
during a flight, `pixi run check mission` judges it on ground truth (target miss, touchdown,
still standing afterwards) and plots the ground track and height into `<run>/check/`.

## State estimation (M5)

```sh
pixi run hop estimate:=true          # hop on the ESKF's /odometry/filtered instead of ground truth
pixi run mission estimate:=true      # same for FlyMission
bash ros/ws.sh ros2 run rocket_estimation replay recordings/<run>   # filter over a recording vs truth
```

`rocket_estimation estimator` fuses IMU A (60 Hz), both GNSS receivers (position, primary
velocity), the barometer, the radar altimeter and the two laser range finders in an
error-state Kalman filter and publishes `nav_msgs/Odometry` on `/odometry/filtered` with
the same convention as `/ground_truth/odom`. It starts on the pad from the first GNSS fix
and the vehicle's reported attitude; lever arms come from the URDF. No TF is published.

Landing debug view: `pixi run sim-gui` (or `sim.launch.py rviz:=true`) opens RViz with
`rocket_bringup/config/landing_debug.rviz`: the vehicle, the estimate (and ground truth,
off by default), the pad layout in map with the markers seen in the last 0.5 s highlighted
(`/pad/markers`), the pad fix (`/pad/pose`), and both ArUco cameras annotated
(`/camera/aruco_a|b/debug`: markers outlined in their tier colour with id and tier
T/M/H, rejected candidates in red, the whole layout reprojected from the fix in yellow,
and the fix statistics). The pad node runs with `estimate:=true`; the debug images are
only rendered while something subscribes.

## Flight tests and test campaign (M6)

All closed-loop tests run in Godot, judged from its ground truth:

```sh
pixi run test-sim                 # both suites (tests/flight/mission.json, hop.json); exit code 1 on a failure
pixi run test-sim mission         # one suite; GODOT=/path/to/godot, GODOT_ARGS="--sim-speed=2"
pixi run test-py                  # unit tests without a simulation
```

The script starts the bridges and the flight software (on the estimate) itself and runs Godot
with `--test-suite=<suite>`; results in `recordings/tests/<suite>-<time>/`.

Simulation speed (fixed physics step, so the results do not change): `godot --path . --
--sim-speed=2 --render-fps=30`, or the SimSpeed node in world.tscn. Its overlay shows the
measured real-time factor and where the frame time goes.

Many dispersed missions flown one after another in Godot by the real flight software, judged
from Godot's ground truth:

```sh
pixi run sim                                         # terminal 1
pixi run mission estimate:=true campaign:=true       # terminal 2: flight software + campaign operator
godot --path . -- --mc-name=ref --mc-runs=200        # or tick TestCampaign.enabled in world.tscn and Play
pixi run campaign-report ref                         # recordings/montecarlo/ref/report.md + montecarlo.png
```

Options: `--mc-targets=envelope` (targets across the flight envelope), `--mc-wind=5` (steady wind
U(0, 5) m/s), `--mc-gust=1`, `--mc-wind-known=0.5` (tell the guidance the wind, 0.5 m/s error),
`--mc-cancel-rate=0.1`, `--mc-seed=1`, `--mc-only-run=17` (fly one run again, same draw), `--mc-quit`.
A campaign resumes where it stopped. One run takes about 100 s of wall time.

On a vehicle loss (hard landing, body impact, tip-over, touchdown with the legs stowed, or key
K) the rocket breaks into burning, charred parts; the campaign puts it back for the next run.
