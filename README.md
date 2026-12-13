# ros2godot rocket sim

Godot 4.7 rocket-lander simulation bridged to ROS 2 Jazzy over POSIX shared memory.
Native GDExtension nodes write sensor, TF and clock streams to `/dev/shm`; Python
`rclpy` nodes republish them on ROS topics (and feed ROS TF back into Godot).

Linux x86_64 only. All tooling comes from [pixi](https://pixi.sh).

## Quick start

```sh
pixi run build          # build the GDExtensions (debug) into addons/ros2godot/bin
pixi run sim            # start the ROS 2 bridges + robot_state_publisher
# open the project in Godot 4.7 and run world.tscn
pixi run sim-gui        # alternative: also starts joint_state_publisher_gui, RViz2 and the sensor dashboard
pixi run plots          # sensor dashboard on its own (IMU, cameras, LiDAR, clock)
pixi run record         # record 60 s of sensor data + Godot ground truth to recordings/
pixi run check          # check the newest recording against ground truth (IMU, cameras)
```

`pixi run build-release` builds the `template_release` libraries used by exports.
`pixi run clean` removes build trees and built libraries.

## Layout

| Path | Contents |
|---|---|
| `world.tscn` | main scene (clock source, environment, map, rocket) |
| `rocket/` | rocket scene, `RocketPhysics`, effects, flame shader, throttle smoke test |
| `maps/gm_flatgrass/` | terrain scene and assets |
| `addons/ros2godot/` | `.gdextension` descriptors, `TfFrame` helper script, built libraries in `bin/` |
| `src/` | C++ extension sources and the shared-memory ABI headers ([src/README.md](src/README.md)) |
| `ros/` | ROS 2 colcon workspace: interfaces, URDF, Godot bridges, launch, sim tools, and the guidance/control packages to come ([ros/README.md](ros/README.md)) |
| `recordings/` | output of `pixi run record` (gitignored) |
| `CMakeLists.txt` | extension build (godot-cpp fetched at a pinned commit) |
