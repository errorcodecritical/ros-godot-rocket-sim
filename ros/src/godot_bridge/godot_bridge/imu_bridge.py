#!/usr/bin/env python3
"""Discover Godot IMU sensors and publish their samples as sensor_msgs/Imu.

Each IMU segment holds a config block and a ring of samples (format IMU_FORMAT,
see src/common/sensor_ipc.h). Every new sample is published once, in order,
stamped with the simulation time of the physics tick it was taken at. Vectors are
already in the sensor's URDF/TF frame; covariances come from the sensor's noise
settings (diagonal, variance = std^2).
"""

import argparse
import struct
import sys
import time

import rclpy
from rclpy.utilities import remove_ros_args
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from rclpy.node import Node
from builtin_interfaces.msg import Time
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rocket_common.executor import spin
from sensor_msgs.msg import Imu

from godot_bridge.ipc_registry import DATA_IMU, IpcStream, discover_ipc_entries


IMU_FORMAT = 3
IMU_CONFIG = struct.Struct("<3fI48x")           # ipc::ImuConfig, 64 bytes
IMU_RECORD = struct.Struct("<QQ10fII")          # ipc::ImuRecord, 64 bytes
IMU_RECORD_FLAG_INVALID = 1
IMU_RECORD_FLAG_LOCAL_TIME = 2
assert IMU_RECORD.size == 64 and IMU_CONFIG.size == 64


def decode_payload(payload, max_points):
    """Return (config dict, filled ring records oldest first)."""
    orientation_std, angular_velocity_std, acceleration_std, noise = IMU_CONFIG.unpack_from(payload, 0)
    config = {"orientation_std": orientation_std, "angular_velocity_std": angular_velocity_std,
              "linear_acceleration_std": acceleration_std, "noise_injected": bool(noise)}
    records = []
    ring = memoryview(payload)[IMU_CONFIG.size:]
    for slot in range(min(max_points, len(ring) // IMU_RECORD.size)):
        record = IMU_RECORD.unpack_from(ring, slot * IMU_RECORD.size)
        if record[0] != 0:
            records.append(record)
    records.sort(key=lambda r: r[0])
    return config, records


def diagonal(std):
    variance = float(std) ** 2
    return [variance, 0.0, 0.0, 0.0, variance, 0.0, 0.0, 0.0, variance]


class ImuPublisher(Node):
    def __init__(self, args):
        super().__init__(
            "godot_imu_publisher",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        qos = QoSProfile(
            depth=100,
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
            f"Discovering IMU sensors in {self.shm_dir}; "
            "topics and frame IDs come from each IPC registry entry"
        )

    def _discover(self):
        try:
            found = {
                key: sensor
                for key, sensor in discover_ipc_entries(self.shm_dir).items()
                if sensor["stream_type"] == "imu"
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
            topic = sensor["topic_name"] or f"/{sensor['ipc_id']}/data"
            frame_id = sensor["frame_id"] or sensor["ipc_id"]
            if state is None:
                self.streams[key] = {
                    "descriptor": sensor,
                    "stream": IpcStream(sensor["shm_name"], self.shm_dir),
                    "publisher": self.create_publisher(Imu, topic, self.qos),
                    "topic": topic,
                    "frame_id": frame_id,
                    "last_sequence": 0,
                    "last_index": 0,
                    "dropped": 0,
                    "warned_local_time": False,
                }
                self.get_logger().info(
                    f"Discovered IMU {sensor['ipc_id']} -> {topic} "
                    f"(frame {frame_id})"
                )
                continue

            if state["descriptor"]["shm_name"] != sensor["shm_name"]:
                state["stream"].set_name(sensor["shm_name"])
                state["last_sequence"] = 0
                state["last_index"] = 0
            if state["topic"] != topic:
                self.destroy_publisher(state["publisher"])
                state["publisher"] = self.create_publisher(Imu, topic, self.qos)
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
                    f"Cannot read IMU {sensor['descriptor']['ipc_id']}: {exc}"
                )
                sensor["stream"].close()
                continue
            if frame is None or frame["data_type"] != DATA_IMU:
                continue
            if frame["sequence"] == sensor["last_sequence"]:
                continue
            sensor["last_sequence"] = frame["sequence"]
            if frame["format"] != IMU_FORMAT:
                self.get_logger().error(
                    f"IMU {sensor['descriptor']['ipc_id']} uses sample format {frame['format']}; "
                    f"expected {IMU_FORMAT} (rebuild the GDExtensions: pixi run build)",
                    throttle_duration_sec=10.0,
                )
                continue
            config, records = decode_payload(frame["payload"], frame["max_points"])
            covariances = (diagonal(config["orientation_std"]),
                           diagonal(config["angular_velocity_std"]),
                           diagonal(config["linear_acceleration_std"]))
            if not records:
                continue
            if records[-1][0] < sensor["last_index"]:
                sensor["last_index"] = 0          # sensor restarted (new Godot run)
            fresh = [r for r in records if r[0] > sensor["last_index"]]
            if not fresh:
                continue
            if sensor["last_index"] and fresh[0][0] > sensor["last_index"] + 1:
                lost = fresh[0][0] - sensor["last_index"] - 1
                sensor["dropped"] += lost
                self.get_logger().warning(
                    f"IMU {sensor['descriptor']['ipc_id']}: ring overrun, {lost} samples lost "
                    f"({sensor['dropped']} total); increase --poll-hz",
                    throttle_duration_sec=5.0,
                )
            sensor["last_index"] = fresh[-1][0]
            for index, sim_time_ns, *values, flags, _reserved in fresh:
                if flags & IMU_RECORD_FLAG_INVALID:
                    continue
                if flags & IMU_RECORD_FLAG_LOCAL_TIME and not sensor["warned_local_time"]:
                    sensor["warned_local_time"] = True
                    self.get_logger().warning(
                        f"IMU {sensor['descriptor']['ipc_id']}: no GodotClockSource in the scene; "
                        "stamps use node-local time and will not match /clock")
                message = Imu()
                message.header.stamp = Time(sec=sim_time_ns // 1_000_000_000,
                                            nanosec=sim_time_ns % 1_000_000_000)
                message.header.frame_id = sensor["frame_id"]
                (message.orientation.x, message.orientation.y,
                 message.orientation.z, message.orientation.w) = values[0:4]
                (message.angular_velocity.x, message.angular_velocity.y,
                 message.angular_velocity.z) = values[4:7]
                (message.linear_acceleration.x, message.linear_acceleration.y,
                 message.linear_acceleration.z) = values[7:10]
                (message.orientation_covariance, message.angular_velocity_covariance,
                 message.linear_acceleration_covariance) = covariances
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
    node = ImuPublisher(args)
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
