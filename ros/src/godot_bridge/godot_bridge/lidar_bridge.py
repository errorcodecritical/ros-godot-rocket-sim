#!/usr/bin/env python3
"""Discover Godot LiDAR sensors and publish their scans as PointCloud2."""

import argparse
import sys
import time

import numpy as np
import rclpy
from rclpy.utilities import remove_ros_args
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rocket_common.executor import spin
from sensor_msgs.msg import PointCloud2, PointField

from godot_bridge.ipc_registry import DATA_LIDAR, IpcStream, discover_ipc_entries


POINT_STRIDE = 4
POINT_SIZE = POINT_STRIDE * 4
POINT_FIELDS = [
    PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
    PointField(name="ring", offset=16, datatype=PointField.UINT16, count=1),
    PointField(name="time", offset=18, datatype=PointField.FLOAT32, count=1),
]
ROS_POINT_DTYPE = np.dtype(
    [
        ("x", "<f4"),
        ("y", "<f4"),
        ("z", "<f4"),
        ("intensity", "<f4"),
        ("ring", "<u2"),
        ("time", "<f4"),
    ]
)
POINT_STEP = ROS_POINT_DTYPE.itemsize


class LidarPointCloudPublisher(Node):
    def __init__(self, args):
        super().__init__(
            "godot_lidar_publisher",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        qos = QoSProfile(
            depth=1,
            reliability=(
                ReliabilityPolicy.RELIABLE
                if args.qos == "reliable"
                else ReliabilityPolicy.BEST_EFFORT
            ),
        )
        self.qos = qos
        self.shm_dir = args.shm_dir
        self.poll_hz = args.poll_hz
        self.streams = {}
        self.last_discovery = 0.0
        self.timer = self.create_timer(1.0 / self.poll_hz, self._poll)
        self.get_logger().info(
            f"Discovering LiDAR sensors in {self.shm_dir}; "
            "topics and frame IDs come from each IPC registry entry"
        )

    def _discover(self):
        try:
            found = {
                key: sensor
                for key, sensor in discover_ipc_entries(self.shm_dir).items()
                if sensor["stream_type"] == "lidar"
            }
        except OSError as exc:
            self.get_logger().error(f"Cannot read IPC registry: {exc}")
            return

        for key in list(self.streams):
            if key not in found:
                state = self.streams.pop(key)
                state["stream"].close()
                self.destroy_publisher(state["publisher"])

        for key, sensor in found.items():
            state = self.streams.get(key)
            topic = sensor["topic_name"] or f"/{sensor['ipc_id']}/points"
            frame_id = sensor["frame_id"] or sensor["ipc_id"]
            if state is None:
                self.streams[key] = {
                    "descriptor": sensor,
                    "stream": IpcStream(sensor["shm_name"], self.shm_dir),
                    "publisher": self.create_publisher(PointCloud2, topic, self.qos),
                    "topic": topic,
                    "frame_id": frame_id,
                    "last_sequence": 0,
                }
                self.get_logger().info(
                    f"Discovered LiDAR {sensor['ipc_id']} -> {topic} "
                    f"(frame {frame_id})"
                )
                continue

            if state["descriptor"]["shm_name"] != sensor["shm_name"]:
                state["stream"].set_name(sensor["shm_name"])
                state["last_sequence"] = 0
            if state["topic"] != topic:
                self.destroy_publisher(state["publisher"])
                state["publisher"] = self.create_publisher(PointCloud2, topic, self.qos)
                state["topic"] = topic
            state["frame_id"] = frame_id
            state["descriptor"] = sensor

    def _poll(self):
        now = time.monotonic()
        if now - self.last_discovery >= 0.5:
            self.last_discovery = now
            self._discover()

        for sensor in self.streams.values():
            try:
                frame = sensor["stream"].read_frame()
            except (OSError, ValueError, BufferError) as exc:
                self.get_logger().error(
                    f"Cannot read LiDAR {sensor['descriptor']['ipc_id']}: {exc}"
                )
                sensor["stream"].close()
                continue
            if frame is None or frame["data_type"] != DATA_LIDAR:
                continue
            if frame["sequence"] == sensor["last_sequence"]:
                continue
            if frame["sequence"] < sensor["last_sequence"]:
                sensor["last_sequence"] = 0

            expected_size = frame["max_points"] * POINT_SIZE
            if (
                frame["format"] != 1
                or frame["payload_bytes"] != expected_size
                or frame["point_count"] > frame["max_points"]
            ):
                self.get_logger().error(
                    f"Invalid point layout from {sensor['descriptor']['ipc_id']}"
                )
                continue
            sensor["last_sequence"] = frame["sequence"]

            points = np.frombuffer(
                frame["payload"], dtype="<f4"
            ).reshape(frame["max_points"], POINT_STRIDE)
            hits = points[points[:, 3] > 0.0]

            ros_points = np.empty(len(hits), dtype=ROS_POINT_DTYPE)
            # Sensor-local Godot -> ROS, same convention as src/common/frames.h and the
            # URDF: ros (x, y, z) = godot (x, -z, y).
            ros_points["x"] = hits[:, 0]
            ros_points["y"] = -hits[:, 2]
            ros_points["z"] = hits[:, 1]
            ros_points["intensity"] = hits[:, 3]
            ros_points["ring"] = 0
            ros_points["time"] = 0.0

            message = PointCloud2()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = sensor["frame_id"]
            message.height = 1
            message.width = len(ros_points)
            message.fields = POINT_FIELDS
            message.is_bigendian = False
            message.point_step = POINT_STEP
            message.row_step = message.point_step * message.width
            message.is_dense = True
            message.data = ros_points.tobytes()
            sensor["publisher"].publish(message)

    def destroy_node(self):
        for sensor in self.streams.values():
            sensor["stream"].close()
            self.destroy_publisher(sensor["publisher"])
        self.streams.clear()
        return super().destroy_node()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--shm-dir", default="/dev/shm")
    parser.add_argument("--poll-hz", type=float, default=200.0)
    parser.add_argument("--qos", choices=["reliable", "best_effort"], default="reliable",
                        help="sensor topic reliability")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:] if argv is None else argv)
    if args.poll_hz <= 0.0:
        parser.error("--poll-hz must be greater than zero")
    return args


def main(argv=None):
    args = parse_args(argv)
    rclpy.init(args=None)
    node = LidarPointCloudPublisher(args)
    try:
        spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv[1:])