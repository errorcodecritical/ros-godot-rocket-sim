#!/usr/bin/env python3
"""Discover Godot camera sensors and publish sensor_msgs/Image + CameraInfo.

Each camera segment holds a CameraConfig block and an RGB8 frame (format
CAMERA_FORMAT, see src/common/sensor_ipc.h). Frames are stamped with the
simulation time of the physics state they were rendered from. CameraInfo is
published next to the image (<topic namespace>/camera_info) with the same stamp
and frame_id; the intrinsics are those of an ideal pinhole derived from the
Godot camera's FOV, aspect mode and resolution (no distortion). frame_id should
be the camera's URDF optical frame (z forward, x right, y down).
"""

import argparse
import math
import struct
import sys
import time

import rclpy
from rclpy.utilities import remove_ros_args
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rocket_common.executor import spin
from builtin_interfaces.msg import Time
from sensor_msgs.msg import CameraInfo, Image

from godot_bridge.ipc_registry import DATA_CAMERA, IpcStream, discover_ipc_entries


CAMERA_FORMAT = 3
CAMERA_CONFIG = struct.Struct("<fIIfff40x")      # ipc::CameraConfig, 64 bytes
CAMERA_FLAG_LOCAL_TIME = 2
KEEP_WIDTH = 0
PROJECTION_PERSPECTIVE = 0
assert CAMERA_CONFIG.size == 64


def info_topic(image_topic):
    """/camera/x/image_raw -> /camera/x/camera_info (image_transport convention)."""
    namespace = image_topic.rsplit("/", 1)[0]
    return f"{namespace}/camera_info"


def pinhole_info(config, width, height):
    """CameraInfo for an ideal Godot perspective camera, or None if not perspective."""
    fov_deg, keep_aspect, projection, _size, _near, _far = config
    if projection != PROJECTION_PERSPECTIVE or not 0.0 < fov_deg < 180.0:
        return None
    half = math.tan(math.radians(fov_deg) / 2.0)
    # Godot's fov spans the height (KEEP_HEIGHT, default) or the width; pixels are square.
    focal = (width / 2.0) / half if keep_aspect == KEEP_WIDTH else (height / 2.0) / half
    cx, cy = (width - 1) / 2.0, (height - 1) / 2.0   # pixel centres at integer coordinates
    info = CameraInfo()
    info.width, info.height = width, height
    info.distortion_model = "plumb_bob"
    info.d = [0.0] * 5
    info.k = [focal, 0.0, cx, 0.0, focal, cy, 0.0, 0.0, 1.0]
    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    info.p = [focal, 0.0, cx, 0.0, 0.0, focal, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return info


class CameraImagePublisher(Node):
    def __init__(self, args):
        super().__init__(
            "godot_camera_publisher",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.qos = QoSProfile(
            depth=1,
            reliability=(
                ReliabilityPolicy.RELIABLE
                if args.qos == "reliable"
                else ReliabilityPolicy.BEST_EFFORT
            ),
        )
        self.shm_dir = args.shm_dir
        self.poll_hz = args.poll_hz
        self.streams = {}
        self.last_discovery = 0.0
        self.timer = self.create_timer(1.0 / self.poll_hz, self._poll)
        self.get_logger().info(
            f"Discovering camera sensors in {self.shm_dir}; "
            "topics and frame IDs come from each IPC registry entry"
        )

    def _discover(self):
        try:
            found = {
                key: sensor
                for key, sensor in discover_ipc_entries(self.shm_dir).items()
                if sensor["stream_type"] == "camera"
            }
        except OSError as exc:
            self.get_logger().error(f"Cannot read IPC registry: {exc}")
            return

        for key in list(self.streams):
            if key not in found:
                state = self.streams.pop(key)
                state["stream"].close()
                self.destroy_publisher(state["publisher"])
                self.destroy_publisher(state["info_publisher"])

        for key, sensor in found.items():
            state = self.streams.get(key)
            topic = sensor["topic_name"] or f"/{sensor['ipc_id']}/image_raw"
            frame_id = sensor["frame_id"] or sensor["ipc_id"]
            if state is None:
                self.streams[key] = {
                    "descriptor": sensor,
                    "stream": IpcStream(sensor["shm_name"], self.shm_dir),
                    "publisher": self.create_publisher(Image, topic, self.qos),
                    "info_publisher": self.create_publisher(CameraInfo, info_topic(topic), self.qos),
                    "topic": topic,
                    "frame_id": frame_id,
                    "last_sequence": 0,
                    "warned_local_time": False,
                    "warned_projection": False,
                }
                self.get_logger().info(
                    f"Discovered camera {sensor['ipc_id']} -> {topic} "
                    f"(frame {frame_id})"
                )
                continue

            if state["descriptor"]["shm_name"] != sensor["shm_name"]:
                state["stream"].set_name(sensor["shm_name"])
                state["last_sequence"] = 0
            if state["topic"] != topic:
                self.destroy_publisher(state["publisher"])
                self.destroy_publisher(state["info_publisher"])
                state["publisher"] = self.create_publisher(Image, topic, self.qos)
                state["info_publisher"] = self.create_publisher(
                    CameraInfo, info_topic(topic), self.qos)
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
                    f"Cannot read camera {sensor['descriptor']['ipc_id']}: {exc}"
                )
                sensor["stream"].close()
                continue
            if frame is None or frame["data_type"] != DATA_CAMERA:
                continue
            if frame["sequence"] == sensor["last_sequence"]:
                continue
            if frame["sequence"] < sensor["last_sequence"]:
                sensor["last_sequence"] = 0

            ipc_id = sensor["descriptor"]["ipc_id"]
            if frame["format"] != CAMERA_FORMAT:
                self.get_logger().error(
                    f"Camera {ipc_id} uses image format {frame['format']}; expected "
                    f"{CAMERA_FORMAT} (rebuild the GDExtensions: pixi run build)",
                    throttle_duration_sec=10.0,
                )
                continue
            width, height = frame["width"], frame["height"]
            if frame["payload_bytes"] != CAMERA_CONFIG.size + width * height * 3:
                self.get_logger().error(f"Invalid image dimensions from {ipc_id}")
                continue
            sensor["last_sequence"] = frame["sequence"]
            if frame["flags"] & CAMERA_FLAG_LOCAL_TIME and not sensor["warned_local_time"]:
                sensor["warned_local_time"] = True
                self.get_logger().warning(
                    f"Camera {ipc_id}: no GodotClockSource in the scene; stamps will not match /clock")

            stamp_ns = frame["timestamp_ns"]
            stamp = Time(sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000)
            message = Image()
            message.header.stamp = stamp
            message.header.frame_id = sensor["frame_id"]
            message.width = width
            message.height = height
            message.encoding = "rgb8"
            message.is_bigendian = 0
            message.step = width * 3
            message.data = frame["payload"][CAMERA_CONFIG.size:]
            sensor["publisher"].publish(message)

            info = pinhole_info(CAMERA_CONFIG.unpack_from(frame["payload"], 0), width, height)
            if info is None:
                if not sensor["warned_projection"]:
                    sensor["warned_projection"] = True
                    self.get_logger().warning(
                        f"Camera {ipc_id} is not a perspective camera; no CameraInfo published")
                continue
            info.header = message.header
            sensor["info_publisher"].publish(info)

    def destroy_node(self):
        for sensor in self.streams.values():
            sensor["stream"].close()
            self.destroy_publisher(sensor["publisher"])
            self.destroy_publisher(sensor["info_publisher"])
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
    node = CameraImagePublisher(args)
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
