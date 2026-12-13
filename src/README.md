# GDExtension modules

One shared library per directory, each loaded through its own descriptor in
`addons/ros2godot/`:

| Module | Classes |
|---|---|
| `camera_sensor` | `CameraSensorROS` (Camera3D) |
| `imu_sensor` | `IMUSensorROS` (Node3D) |
| `lidar_sensor` | `LiDARSensorROS` (Node3D) |
| `tf` | `TfPublisherROS`, `TfSubscriberROS` (Node3D), `GodotClockSource` (Node) |
| `common/` | header-only IPC ABI shared by all modules (`sensor_ipc.h`, `tf_ipc.h`) |

## Building

```sh
pixi run build                       # template_debug, all modules
pixi run build-release               # template_release
# manual / partial:
cmake -S . -B build/template_debug -G Ninja -DGODOTCPP_TARGET=template_debug \
      -DROS2GODOT_MODULES="imu_sensor;tf"
cmake --build build/template_debug
```

CMake options: `GODOTCPP_TARGET` (`template_debug` | `template_release`),
`GODOTCPP_API_VERSION` (default `4.7`), `GODOT_CPP_COMMIT` (pinned revision),
`GODOT_CPP_PATH` (use a local godot-cpp checkout instead of fetching; also read
from the environment), `ROS2GODOT_MODULES`, `ROS2GODOT_OUTPUT_DIR`.

Output: `addons/ros2godot/bin/lib<module>.linux.<target>.x86_64.so`. Debug and
release libraries have distinct names and map to `linux.debug` / `linux.release`
in the `.gdextension` files. Restart the Godot editor after rebuilding.

To target another Godot version, change `GODOT_CPP_COMMIT` and
`GODOTCPP_API_VERSION` in `CMakeLists.txt` and `compatibility_minimum` in the
four `.gdextension` files.

## Nodes

All nodes are inactive in the editor; they open their IPC in `_ready` and
release it in `_exit_tree`.

- **CameraSensorROS**: `ipc_id`, `topic_name`, `frame_id` (use the camera's URDF
  `*_optical_frame`), `stream_rate_hz`, plus all `Camera3D` projection settings.
  Renders through its own capture viewport only on frames where a capture is due
  (`UPDATE_ONCE`), reads it back after drawing and publishes RGB8 with a
  `CameraConfig` block (FOV, aspect mode, projection) so the bridge can publish
  `CameraInfo`. Frames are stamped with the sim time of the rendered physics state.
  Place it inside a `SubViewport` with `render_target_update_mode` = Disabled (keeps it
  from becoming the main camera without rendering twice), driven by a
  `RemoteTransform3D`, as in `rocket/rocket_lander.tscn`.
- **IMUSensorROS**: `ipc_id`, `topic_name`, `frame_id`, `update_rate_hz`,
  `use_project_gravity` (default on: gravity = project `physics/3d/default_gravity*`),
  `gravity` (used when `use_project_gravity` is off), `use_body_velocity` (default on),
  noise group `orientation_noise_std` (rad), `angular_velocity_noise_std` (rad/s),
  `linear_acceleration_noise_std` (m/s²), `noise_seed` (0 = derived from `ipc_id`).
  Every `1/update_rate_hz` of physics time it reports, in the sensor's URDF/TF frame:
  orientation, the mean angular velocity over the interval (rotation vector between
  samples, double precision) and the mean specific force over the interval. With
  `use_body_velocity` it integrates every physics tick the physics engine's velocity
  change of the sensor point on the nearest `RigidBody3D` ancestor (rigid mount assumed),
  rotated into that tick's sensor frame; otherwise it differences global positions
  (extra lag, float32 noise far from the origin). Noise stds > 0 add white Gaussian
  noise; the ROS covariances report max(std, floor)² with floors 1e-3 rad, 1e-3 rad/s,
  1e-2 m/s². Samples are stamped with `GodotClockSource` simulation time and kept in a
  64-entry ring, so the bridge publishes every sample even when Godot runs several
  physics ticks per rendered frame. The first sample is flagged invalid.
- **LiDARSensorROS**: Velodyne-style pattern (`vertical_channels`,
  `min/max_vertical_angle_deg`, `horizontal_steps`, `scan_frequency_hz`,
  `max_range`, `collision_mask`), optional point visualisation, plus `ipc_id`,
  `topic_name`, `frame_id`. Scan time beyond the configured rate is dropped,
  never caught up.
- **TfPublisherROS**: publishes the transform between `parent_node_path` and
  `child_node_path` (both must be Node3Ds with a `frame_id`, e.g. `TfFrame`).
  `is_static` selects `/tf_static` semantics (heartbeat only after the first
  publish); otherwise `publish_rate_hz` applies. Publishers sharing an `ipc_id`
  share one TF block (default `tf_tree`). Use static publishers only for fixed
  joints.
- **TfSubscriberROS**: applies ROS TF for one parent/child pair to the child
  node, read from the bridge-owned block (`ipc_id`, default `tf_ros`).
- **ChannelPublisherROS** / **ChannelSubscriberROS** (`channel` module): a named
  float64 vector in either direction ("channel" stream, see below). The publisher
  (`ipc_id`, `topic_name`, `frame_id`, `schema`, `value_names`) creates its segment on
  the first `publish(values)` and stamps it with sim time; `channel_bridge` turns it into
  the ROS message its `schema` names (`joint_state`, `actuator_state`). The subscriber
  (`ipc_id`, `shm_dir`, `rescan_interval_s`) follows the freshest bridge-owned segment;
  call `poll()` each physics tick, then `get_values()`, `get_value_names()`,
  `get_age_s()` (wall seconds since the bridge wrote; INF if never). The core is plain
  C++ in `common/channel_ipc.h`, tested without Godot by `pixi run test-ipc`.
- **GodotClockSource**: accumulates physics delta into a `clock` stream
  (reserved `ipc_id` `ros_clock`) that drives ROS `/clock`.

## Shared-memory ABI

`common/sensor_ipc.h` is mirrored by `ros/src/godot_bridge/godot_bridge/ipc_registry.py`;
`common/tf_ipc.h` by `ros/src/godot_bridge/godot_bridge/tf_shm.py`. Change both sides together and
bump the ABI version on any layout change.

- Registry: `/godot_ipc_registry_<pid>_<start-ticks>` (`GDIPCREG`, ABI 2,
  `flock`-guarded). Entries hold `ipc_id`, stream type, segment name, topic,
  frame ID.
- Data segments: `/godot_ipc_<pid>_<start-ticks>_<ipc_id>` with a 72-byte
  `GDIPCDAT` header followed by the payload. The `sequence` field is odd while a
  frame is written and even when published; readers accept a copy only if the
  same even value is seen before and after.
- Payloads: camera = packed RGB8 (format 1) / RGBA8 (2); LiDAR = `max_points` ×
  4 float32 `(x, y, z, hit)` in sensor-local Godot coordinates; IMU (format 3) =
  64-byte `ImuConfig` (reported stds, noise flag) followed by a ring of `max_points`
  64-byte `ImuRecord`s (sample index, simulation time, quaternion xyzw, angular
  velocity, specific force, flags; slot = (index-1) % max_points, `timestamp_ns` =
  newest sample's simulation time); clock = header only,
  `timestamp_ns` is simulation time; camera (format 3) = 64-byte `CameraConfig` then
  RGB8 rows, `timestamp_ns` = sim time of the rendered state. LiDAR `timestamp_ns` is
  CLOCK_MONOTONIC.
- `SimClockReader` (in `sensor_ipc.h`) lets any module read `GodotClockSource`'s
  simulation time in-process, so sensors can stamp samples on the `/clock` time base.
- TF block (`GDTFTREE`, ABI 3): up to 256 × 304-byte records with parent/child
  frame, topic, translation, quaternion, publisher ID and static flag; stale
  after 2 s without a heartbeat.
- Channel (data type 5, format 2): 128-byte `ChannelConfig` (schema, value count,
  names size, writer's CLOCK_MONOTONIC write time, newest sample index, ring capacity),
  then a ring of `{sample index, stamp, float64 values}` records, then '\n'-separated
  value names. Godot→ROS segments are registered (stream type `channel`, ring of 64, so
  the bridge gets every sample even when Godot runs several physics ticks per frame);
  ROS→Godot segments are owned by the bridge (`/godot_ipc_<bridge session>_<ipc_id>`,
  unregistered), found by scanning `shm_dir` (freshest writer wins), and read newest-only.
- `ipc_id` must match `[A-Za-z0-9_-]{1,63}` and be unique per Godot process.

## Coordinate convention

`common/frames.h` is the single Godot↔ROS axis mapping, identical to the URDF's:
ROS `(x, y, z)` = Godot `(x, −z, y)`. It is used for world frames and for every
node/link frame: a Godot node's local axes correspond to the ROS frame of the same
name under this mapping. TF (`tf` module), IMU data and LiDAR points
(`godot_bridge/lidar_bridge.py`) all use it, so sensor data agrees with the TF
tree built from the URDF. Place sensor nodes so their local axes match their URDF link.
