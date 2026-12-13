#!/usr/bin/env bash
# Run a command with the ROS 2 workspace (ros/install) sourced, building it first if
# it has never been built. Used by the pixi tasks: `bash ros/ws.sh ros2 launch ...`.
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ ! -f "$WS/install/setup.bash" ]; then
    echo "[ws] ros/install is missing; building the workspace first (pixi run ros-build)" >&2
    (cd "$WS" && colcon build --symlink-install --cmake-args -G Ninja -DBUILD_TESTING=OFF) || exit 1
fi
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
exec "$@"
