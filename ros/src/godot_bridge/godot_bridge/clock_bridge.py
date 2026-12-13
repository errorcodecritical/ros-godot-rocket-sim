#!/usr/bin/env python3
"""Publish Godot's simulation clock while a game process is running."""

import argparse
import sys
import time

import rclpy
from rclpy.utilities import remove_ros_args
from rclpy.executors import ExternalShutdownException
from builtin_interfaces.msg import Time as RosTime
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rocket_common.executor import spin
from rosgraph_msgs.msg import Clock as ClockMessage

from godot_bridge.ipc_registry import DATA_CLOCK, IpcStream, discover_ipc_entries


def ros_time_from_nanoseconds(timestamp_ns):
    result = RosTime()
    result.sec, result.nanosec = divmod(timestamp_ns, 1_000_000_000)
    return result


def is_new_clock_time(timestamp_ns, last_timestamp_ns):
    return timestamp_ns > 0 and timestamp_ns != last_timestamp_ns


class GodotClockPublisher(Node):
    def __init__(self, args):
        super().__init__(
            "godot_clock_publisher",
            parameter_overrides=[Parameter("use_sim_time", value=False)],
        )
        self.shm_dir = args.shm_dir
        self.poll_hz = args.poll_hz
        self.streams = {}
        self.last_discovery = 0.0
        self.warned_missing_clock = False
        self.warned_multiple_clocks = False
        self.publisher = self.create_publisher(
            ClockMessage,
            "/clock",
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.timer = self.create_timer(
            1.0 / self.poll_hz,
            self._poll,
            clock=Clock(clock_type=ClockType.SYSTEM_TIME),
        )

    def _discover(self):
        try:
            found = {
                key: sensor
                for key, sensor in discover_ipc_entries(self.shm_dir).items()
                if sensor["stream_type"] == "clock"
            }
        except OSError as exc:
            self.get_logger().error(f"Cannot read IPC registry: {exc}")
            return

        for key in list(self.streams):
            if key not in found:
                self.streams.pop(key)["stream"].close()

        for key, source in found.items():
            state = self.streams.get(key)
            if state is None:
                self.streams[key] = {
                    "descriptor": source,
                    "stream": IpcStream(source["shm_name"], self.shm_dir),
                    "last_timestamp_ns": None,
                }
            else:
                state["descriptor"] = source

    def _poll(self):
        now = time.monotonic()
        if now - self.last_discovery >= 0.25:
            self.last_discovery = now
            self._discover()

        if len(self.streams) != 1:
            if self.streams and not self.warned_multiple_clocks:
                self.get_logger().error(
                    "Multiple Godot clock sources are active; refusing to publish "
                    "an ambiguous /clock"
                )
                self.warned_multiple_clocks = True
            elif not self.streams and not self.warned_missing_clock:
                self.get_logger().info("Waiting for the Godot game clock")
                self.warned_missing_clock = True
            return

        self.warned_missing_clock = False
        self.warned_multiple_clocks = False
        source = next(iter(self.streams.values()))
        try:
            frame = source["stream"].read_frame()
        except (OSError, ValueError, BufferError) as exc:
            self.get_logger().error(f"Cannot read Godot clock IPC: {exc}")
            source["stream"].close()
            return
        if frame is None:
            return
        if frame["data_type"] != DATA_CLOCK or frame["payload_bytes"] != 0:
            self.get_logger().error("Godot clock IPC has an invalid data layout")
            return

        timestamp_ns = frame["timestamp_ns"]
        if not is_new_clock_time(timestamp_ns, source["last_timestamp_ns"]):
            return
        message = ClockMessage()
        message.clock = ros_time_from_nanoseconds(timestamp_ns)
        self.publisher.publish(message)
        source["last_timestamp_ns"] = timestamp_ns

    def destroy_node(self):
        for source in self.streams.values():
            source["stream"].close()
        self.streams.clear()
        return super().destroy_node()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--shm-dir", default="/dev/shm")
    parser.add_argument("--poll-hz", type=float, default=60.0)
    args = parser.parse_args(remove_ros_args(sys.argv)[1:] if argv is None else argv)
    if args.poll_hz <= 0.0:
        parser.error("--poll-hz must be greater than zero")
    return args


def main(argv=None):
    args = parse_args(argv)
    rclpy.init(args=None)
    node = GodotClockPublisher(args)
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
