#!/usr/bin/env python3
"""Bidirectional Godot <-> ROS 2 TF bridge node.

Two independent directions over one shared-memory contract (see ``tf_shm``):

* godot_to_ros: reads the TF block written by the GDExtension's
  ``TfPublisherROS`` nodes and republishes it on the requested ROS topics
  (``/tf`` for dynamic frames, ``/tf_static`` for static ones).
* ros_to_godot: subscribes to ``/tf`` and ``/tf_static`` and writes a merged
  snapshot into a second TF block, which the GDExtension's
  ``TfSubscriberROS`` nodes read to update in-game transforms. Both static
  and dynamic transforms flow through this block; the subscriber applies
  whichever data it receives.

Normally started by ``ros2 launch rocket_bringup sim.launch.py``; run ``ros2 run godot_bridge tf_bridge --help`` for options.
"""

import argparse
import sys

import rclpy
from rclpy.utilities import remove_ros_args
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rocket_common.executor import spin
from tf2_msgs.msg import TFMessage

from godot_bridge.tf_shm import SharedTfReader, SharedTfWriter


def _transform_to_record(message, topic_name, is_static):
    translation = (
        message.transform.translation.x,
        message.transform.translation.y,
        message.transform.translation.z,
    )
    rotation = (
        message.transform.rotation.x,
        message.transform.rotation.y,
        message.transform.rotation.z,
        message.transform.rotation.w,
    )
    return (
        message.header.frame_id,
        topic_name,
        translation,
        rotation,
        is_static,
    )


class TfBridge(Node):
    def __init__(self, args):
        super().__init__(
            "godot_tf_bridge",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.direction = args.direction
        self.publish_hz = args.publish_hz

        # Godot -> ROS direction.
        self.reader = None
        self.dynamic_publishers = {}
        self.static_publishers = {}
        self.last_static_transforms = {}
        self.last_dynamic_stamp_ns = None
        self.warned_missing_shared_memory = False
        self.warned_empty_snapshot = False
        self.dynamic_qos = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.static_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # ROS -> Godot direction.
        self.writer = None
        self.static_frames = {}
        self.dynamic_frames = {}
        self.warned_no_downstream_data = False

        if self.direction in ("both", "godot_to_ros"):
            self.reader = SharedTfReader(args.ipc_id, args.shm_dir)
            self.create_timer(1.0 / self.publish_hz, self._publish_godot_snapshot)
            self.get_logger().info(
                f"Godot->ROS: reading TF ipc_id={args.ipc_id}; each frame "
                "publisher selects its ROS topic"
            )
        if self.direction in ("both", "ros_to_godot"):
            self.writer = SharedTfWriter(args.downstream_ipc_id, args.shm_dir)
            self.create_subscription(
                TFMessage, "/tf", self._on_dynamic_tf, self.dynamic_qos
            )
            self.create_subscription(
                TFMessage, "/tf_static", self._on_static_tf, self.static_qos
            )
            self.get_logger().info(
                f"ROS->Godot: writing merged TF snapshot to ipc_id="
                f"{args.downstream_ipc_id}"
            )

    # ------------------------------------------------------------------
    # Godot -> ROS
    # ------------------------------------------------------------------

    def _to_message(self, transforms, stamp=None):
        message = TFMessage()
        if stamp is None:
            stamp = self.get_clock().now().to_msg()
        for child, (parent, _topic, translation, rotation, _is_static) in transforms.items():
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = parent
            transform.child_frame_id = child
            transform.transform.translation.x = translation[0]
            transform.transform.translation.y = translation[1]
            transform.transform.translation.z = translation[2]
            transform.transform.rotation.x = rotation[0]
            transform.transform.rotation.y = rotation[1]
            transform.transform.rotation.z = rotation[2]
            transform.transform.rotation.w = rotation[3]
            message.transforms.append(transform)
        return message

    def _publish_godot_snapshot(self):
        try:
            transforms = self.reader.read()
        except (OSError, ValueError) as exc:
            if not self.warned_missing_shared_memory:
                self.warned_missing_shared_memory = True
                self.get_logger().warning(f"Waiting for a valid Godot TF block: {exc}")
            return
        if transforms is None:
            return
        self.warned_missing_shared_memory = False
        if not transforms:
            if not self.warned_empty_snapshot:
                self.warned_empty_snapshot = True
                self.get_logger().warning(
                    "TF IPC is live but has no frames; check TfPublisherROS "
                    "nodes and their frame_id properties"
                )
            return
        self.warned_empty_snapshot = False

        dynamic_by_topic = {}
        static_by_topic = {}
        for child, transform in transforms.items():
            if transform[4]:
                static_by_topic.setdefault(transform[1], {})[child] = transform
            else:
                dynamic_by_topic.setdefault(transform[1], {})[child] = transform

        if dynamic_by_topic:
            now = self.get_clock().now()
            stamp_ns = now.nanoseconds
            if stamp_ns != self.last_dynamic_stamp_ns:
                stamp = now.to_msg()
                for topic, topic_transforms in dynamic_by_topic.items():
                    publisher = self.dynamic_publishers.get(topic)
                    if publisher is None:
                        publisher = self.create_publisher(
                            TFMessage, topic, self.dynamic_qos
                        )
                        self.dynamic_publishers[topic] = publisher
                        self.get_logger().info(f"Publishing dynamic TF on {topic}")
                    publisher.publish(self._to_message(topic_transforms, stamp))
                self.last_dynamic_stamp_ns = stamp_ns

        for topic, topic_transforms in static_by_topic.items():
            publisher = self.static_publishers.get(topic)
            if publisher is None:
                publisher = self.create_publisher(TFMessage, topic, self.static_qos)
                self.static_publishers[topic] = publisher
                self.get_logger().info(f"Publishing static TF on {topic}")
            static_snapshot = tuple(sorted(topic_transforms.items()))
            if static_snapshot != self.last_static_transforms.get(topic):
                publisher.publish(self._to_message(topic_transforms))
                self.last_static_transforms[topic] = static_snapshot

    # ------------------------------------------------------------------
    # ROS -> Godot
    # ------------------------------------------------------------------

    def _write_downstream_snapshot(self):
        merged = {**self.static_frames, **self.dynamic_frames}
        if not merged:
            return
        try:
            self.writer.publish(merged)
        except (OSError, ValueError) as exc:
            self.get_logger().warning(f"Could not write downstream TF block: {exc}")
            return
        self.warned_no_downstream_data = False

    def _on_dynamic_tf(self, message):
        self.dynamic_frames = {
            transform.child_frame_id.lstrip("/"): _transform_to_record(
                transform, "/tf", False
            )
            for transform in message.transforms
        }
        self._write_downstream_snapshot()

    def _on_static_tf(self, message):
        # Static transforms latch: accumulate them, they stay valid until a
        # new static message for the same child frame replaces them.
        for transform in message.transforms:
            self.static_frames[transform.child_frame_id.lstrip("/")] = (
                _transform_to_record(transform, "/tf_static", True)
            )
        self._write_downstream_snapshot()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--direction",
        choices=("both", "godot_to_ros", "ros_to_godot"),
        default="both",
        help="which bridge directions to run (default: both)",
    )
    parser.add_argument(
        "--ipc-id",
        default="tf_tree",
        help="ipc_id of the Godot->ROS TF block (default: tf_tree)",
    )
    parser.add_argument(
        "--downstream-ipc-id",
        default="tf_ros",
        help="ipc_id of the ROS->Godot TF block (default: tf_ros)",
    )
    parser.add_argument("--shm-dir", default="/dev/shm")
    parser.add_argument(
        "--publish-hz",
        type=float,
        default=30.0,
        help="Godot->ROS polling rate in Hz (default: 30)",
    )
    args = parser.parse_args(remove_ros_args(sys.argv)[1:] if argv is None else argv)
    if args.publish_hz <= 0.0:
        parser.error("--publish-hz must be greater than zero")
    return args


def main(argv=None):
    args = parse_args(argv)
    rclpy.init(args=None)
    try:
        node = TfBridge(args)
    except (OSError, ValueError) as exc:
        print(f"Could not start TF shared-memory bridge: {exc}", file=sys.stderr)
        rclpy.shutdown()
        return 1
    try:
        spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.writer is not None:
            node.writer.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))