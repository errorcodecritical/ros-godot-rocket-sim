#!/usr/bin/env python3
"""Bridge "channel" streams (named float64 vectors) between Godot and ROS 2.

Godot -> ROS: every registered channel (ChannelPublisherROS) is published on its
registry topic as the message its schema names, stamped with the sample's sim time:
    joint_state     -> sensor_msgs/JointState            "<joint>/position", "<joint>/velocity"
    actuator_state  -> rocket_interfaces/ActuatorState   rocket_common.vehicle.STATE_NAMES
    navsatfix       -> sensor_msgs/NavSatFix             lat, lon, alt, ENU variances, status
    twist_enu       -> geometry_msgs/TwistWithCovarianceStamped   v_e, v_n, v_u, variance
    fluid_pressure  -> sensor_msgs/FluidPressure         pressure_pa, variance
    range           -> sensor_msgs/Range                 range, min, max, fov, radiation type
    mission_request -> rocket_interfaces/MissionRequest  (Godot test campaign, monte_carlo.gd)
    odometry        -> nav_msgs/Odometry (+ TF with --truth-tf); channel frame_id is
                       "<frame_id> <child_frame_id>"
The channel's registry frame_id becomes header.frame_id.

ROS -> Godot: rocket_interfaces/ActuatorCommand on --command-topic is written to the
channel --command-ipc-id (schema "actuator_command", values vehicle.COMMAND_NAMES),
which ChannelSubscriberROS in the rocket scene reads every physics tick.
"""

import argparse
import math
import sys
import time
from struct import error as struct_error

import rclpy
from rclpy.utilities import remove_ros_args
from builtin_interfaces.msg import Time
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rocket_common.executor import spin
from geometry_msgs.msg import TransformStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import FluidPressure, JointState, NavSatFix, NavSatStatus, Range
from tf2_ros import TransformBroadcaster

from rocket_interfaces.msg import ActuatorCommand, ActuatorState, MissionRequest

from rocket_common import vehicle
from godot_bridge.channel_ipc import ChannelWriter, parse_channel
from godot_bridge.ipc_registry import IpcStream, discover_ipc_entries


def ros_time(ns):
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def to_joint_state(sample, frame_id):
    """JointState from '<joint>/position' and '<joint>/velocity' values."""
    pos, vel = {}, {}
    order = []
    for name, value in zip(sample["names"], sample["values"]):
        joint, _, field = name.rpartition("/")
        if field == "position":
            pos[joint] = value
            order.append(joint)
        elif field == "velocity":
            vel[joint] = value
    msg = JointState()
    msg.header.frame_id = frame_id
    msg.name = order
    msg.position = [pos[j] for j in order]
    msg.velocity = [vel.get(j, 0.0) for j in order]
    return msg


def _u8(value):
    return max(0, min(255, int(value))) if math.isfinite(value) else 0


def to_actuator_state(sample, frame_id):
    v = dict(zip(sample["names"], sample["values"]))
    msg = ActuatorState()
    msg.header.frame_id = frame_id
    e = vehicle.ENGINES
    msg.engine_state = [_u8(v[f"engine_state/{n}"]) for n in e]
    msg.engine_throttle = [float(v[f"engine_throttle/{n}"]) for n in e]
    msg.engine_thrust_n = [float(v[f"engine_thrust_n/{n}"]) for n in e]
    msg.engine_ignitions_left = [_u8(v[f"engine_ignitions_left/{n}"]) for n in e]
    msg.rcs_duty = [float(v[f"rcs_duty/{r}"]) for r in vehicle.RCS]
    msg.legs_deployed = v["legs_deployed"] > 0.5
    msg.lox_kg, msg.rp1_kg, msg.rcs_gas_kg = (float(v[k]) for k in ("lox_kg", "rp1_kg", "rcs_gas_kg"))
    msg.command_age_s = float(v["command_age_s"])
    msg.command_timed_out = v["command_timed_out"] > 0.5
    return msg


def to_navsatfix(sample, frame_id):
    v = dict(zip(sample["names"], sample["values"]))
    msg = NavSatFix()
    msg.header.frame_id = frame_id
    msg.latitude, msg.longitude, msg.altitude = v["latitude_deg"], v["longitude_deg"], v["altitude_m"]
    msg.position_covariance = [v["variance_e"], 0.0, 0.0, 0.0, v["variance_n"], 0.0, 0.0, 0.0, v["variance_u"]]
    msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
    msg.status.status = int(v["status"])
    msg.status.service = NavSatStatus.SERVICE_GPS
    return msg


def to_twist_enu(sample, frame_id):
    v = dict(zip(sample["names"], sample["values"]))
    msg = TwistWithCovarianceStamped()
    msg.header.frame_id = frame_id
    msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z = v["v_e"], v["v_n"], v["v_u"]
    cov = [0.0] * 36
    for i in range(3):
        cov[7 * i] = v["variance"]
        cov[7 * (i + 3)] = 1e6          # angular rate not measured
    msg.twist.covariance = cov
    return msg


def to_fluid_pressure(sample, frame_id):
    v = dict(zip(sample["names"], sample["values"]))
    msg = FluidPressure()
    msg.header.frame_id = frame_id
    msg.fluid_pressure, msg.variance = v["pressure_pa"], v["variance"]
    return msg


def to_range(sample, frame_id):
    v = dict(zip(sample["names"], sample["values"]))
    msg = Range()
    msg.header.frame_id = frame_id
    msg.radiation_type = _u8(v["radiation_type"])
    msg.field_of_view, msg.min_range, msg.max_range = v["field_of_view_rad"], v["min_range_m"], v["max_range_m"]
    msg.range = v["range_m"]          # +inf: nothing within range (REP 117)
    return msg


def to_odometry(sample, frame_id):
    v = dict(zip(sample["names"], sample["values"]))
    parent, _, child = frame_id.partition(" ")
    msg = Odometry()
    msg.header.frame_id = parent
    msg.child_frame_id = child or "base_link"
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    p.x, p.y, p.z = v["x"], v["y"], v["z"]
    q.x, q.y, q.z, q.w = v["qx"], v["qy"], v["qz"], v["qw"]
    t = msg.twist.twist
    t.linear.x, t.linear.y, t.linear.z = v["vx"], v["vy"], v["vz"]
    t.angular.x, t.angular.y, t.angular.z = v["wx"], v["wy"], v["wz"]
    return msg


def to_mission_request(sample, frame_id):
    v = dict(zip(sample["names"], sample["values"]))
    msg = MissionRequest()
    msg.header.frame_id = frame_id
    msg.request_id, msg.run, msg.kind = int(v["request_id"]), int(v["run"]), int(v.get("kind", 0))
    msg.target_east_m, msg.target_north_m, msg.target_up_m = v["target_east_m"], v["target_north_m"], v["target_up_m"]
    msg.tolerance_m, msg.wind_east_mps, msg.wind_north_mps = v["tolerance_m"], v["wind_east_mps"], v["wind_north_mps"]
    msg.cancel_after_s = v["cancel_after_s"]
    return msg


# schema -> (message type, converter, value names that must be present or None)
SCHEMAS = {
    "joint_state": (JointState, to_joint_state, None),
    "actuator_state": (ActuatorState, to_actuator_state, set(vehicle.STATE_NAMES)),
    "navsatfix": (NavSatFix, to_navsatfix, {"latitude_deg", "longitude_deg", "altitude_m", "variance_e",
                                            "variance_n", "variance_u", "status"}),
    "twist_enu": (TwistWithCovarianceStamped, to_twist_enu, {"v_e", "v_n", "v_u", "variance"}),
    "fluid_pressure": (FluidPressure, to_fluid_pressure, {"pressure_pa", "variance"}),
    "range": (Range, to_range, {"range_m", "min_range_m", "max_range_m", "field_of_view_rad", "radiation_type"}),
    "mission_request": (MissionRequest, to_mission_request, {"request_id", "run", "target_east_m", "target_north_m",
                                                            "target_up_m", "tolerance_m", "wind_east_mps",
                                                            "wind_north_mps", "cancel_after_s"}),
    "odometry": (Odometry, to_odometry, {"x", "y", "z", "qx", "qy", "qz", "qw", "vx", "vy", "vz",
                                         "wx", "wy", "wz"}),
}


def command_values(msg):
    """ActuatorCommand -> values in vehicle.COMMAND_NAMES order (NaN/inf rejected)."""
    if (len(msg.engine_throttle) != len(vehicle.ENGINES) or len(msg.grid_fin) != len(vehicle.GRID_FINS)
            or len(msg.rcs) != len(vehicle.RCS)):
        raise ValueError("array sizes do not match the vehicle")
    values = ([*msg.engine_throttle, msg.gimbal_x, msg.gimbal_y, *msg.grid_fin, *msg.rcs]
              + [1.0 if msg.legs_deploy else 0.0])
    if not all(math.isfinite(x) for x in values):
        raise ValueError("non-finite value")
    return values


class ChannelBridge(Node):
    def __init__(self, args):
        super().__init__("godot_channel_bridge",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.args = args
        self.streams = {}
        self.last_discovery = 0.0
        self.warned = set()
        self.writer = None
        self.tf_broadcaster = TransformBroadcaster(self) if args.truth_tf else None
        if args.command_topic:
            self.writer = ChannelWriter(args.command_ipc_id, "actuator_command",
                                        vehicle.COMMAND_NAMES, args.shm_dir)
            # Best effort matches both reliable and best-effort controllers; only the
            # newest command matters.
            self.create_subscription(ActuatorCommand, args.command_topic, self._on_command,
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.get_logger().info(f"ROS->Godot: {args.command_topic} -> channel '{args.command_ipc_id}'")
        # Poll shared memory on the wall clock: a sim-time timer would stall without /clock.
        self.create_timer(1.0 / args.poll_hz, self._poll, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f"Godot->ROS: discovering channels in {args.shm_dir}")

    # ----------------------------------------------------------- ROS -> Godot
    def _on_command(self, msg):
        try:
            values = command_values(msg)
        except ValueError as exc:
            self.get_logger().error(f"Rejected ActuatorCommand: {exc}", throttle_duration_sec=2.0)
            return
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp == 0:
            stamp = self.get_clock().now().nanoseconds
        self.writer.write(values, stamp)

    # ----------------------------------------------------------- Godot -> ROS
    def _discover(self):
        try:
            found = {k: e for k, e in discover_ipc_entries(self.args.shm_dir).items()
                     if e["stream_type"] == "channel"}
        except OSError as exc:
            self.get_logger().error(f"Cannot read IPC registry: {exc}")
            return
        for key in list(self.streams):
            if key not in found:
                state = self.streams.pop(key)
                state["stream"].close()
                if state["publisher"] is not None:
                    self.destroy_publisher(state["publisher"])
        for key, entry in found.items():
            state = self.streams.get(key)
            if state is not None and state["entry"]["shm_name"] == entry["shm_name"] \
                    and state["entry"]["topic_name"] == entry["topic_name"]:
                continue
            if state is not None:
                state["stream"].close()
                if state["publisher"] is not None:
                    self.destroy_publisher(state["publisher"])
            self.streams[key] = {"entry": entry, "stream": IpcStream(entry["shm_name"], self.args.shm_dir),
                                 "publisher": None, "schema": None, "last_sample": 0,
                                 "received": 0, "dropped": 0}

    def _publisher_for(self, state, sample):
        """Create the publisher once the schema is known (it lives in the segment)."""
        schema = sample["schema"]
        ipc_id = state["entry"]["ipc_id"]
        if state["publisher"] is not None and state["schema"] == schema:
            return state["publisher"]
        spec = SCHEMAS.get(schema)
        if spec is None:
            if (ipc_id, schema) not in self.warned:
                self.warned.add((ipc_id, schema))
                self.get_logger().warning(f"Channel '{ipc_id}' has unknown schema '{schema}'; not published")
            return None
        msg_type, _, required = spec
        missing = required - set(sample["names"]) if required else set()
        if missing:
            if (ipc_id, "missing") not in self.warned:
                self.warned.add((ipc_id, "missing"))
                self.get_logger().error(f"Channel '{ipc_id}' ({schema}) lacks values {sorted(missing)[:5]}...")
            return None
        topic = state["entry"]["topic_name"] or f"/{ipc_id}"
        if state["publisher"] is not None:
            self.destroy_publisher(state["publisher"])
        state["publisher"] = self.create_publisher(msg_type, topic, QoSProfile(depth=100))
        state["schema"] = schema
        self.get_logger().info(f"Channel '{ipc_id}' ({schema}) -> {topic}")
        return state["publisher"]

    def _poll(self):
        now = time.monotonic()
        if now - self.last_discovery >= 0.5:
            self.last_discovery = now
            self._discover()
        for state in self.streams.values():
            try:
                sample = parse_channel(state["stream"].read_frame())
            except (OSError, ValueError, BufferError, UnicodeDecodeError, struct_error) as exc:
                self.get_logger().error(f"Cannot read channel {state['entry']['ipc_id']}: {exc}",
                                        throttle_duration_sec=5.0)
                state["stream"].close()
                continue
            if sample is None or sample["sample_count"] == state["last_sample"]:
                continue
            if sample["sample_count"] < state["last_sample"]:
                state["last_sample"] = 0            # writer restarted (new Godot run)
            fresh = [r for r in sample["samples"] if r[0] > state["last_sample"]]
            if not fresh:
                continue
            # Only samples that fell out of the ring before we read them are lost.
            gap = fresh[0][0] - state["last_sample"] - 1 if state["last_sample"] else 0
            if gap > 0:
                state["dropped"] += gap
                total = state["dropped"] + state["received"] + len(fresh)
                self.get_logger().warning(
                    f"Channel '{state['entry']['ipc_id']}': {state['dropped']} of {total} samples "
                    f"lost to ring overrun ({100 * state['dropped'] / total:.1f}%); raise --poll-hz",
                    throttle_duration_sec=10.0)
            state["received"] += len(fresh)
            state["last_sample"] = fresh[-1][0]
            publisher = self._publisher_for(state, sample)
            if publisher is None:
                continue
            convert = SCHEMAS[sample["schema"]][1]
            for _index, stamp_ns, values in fresh:
                try:
                    msg = convert({"names": sample["names"], "values": values}, state["entry"]["frame_id"])
                except (KeyError, ValueError, TypeError, OverflowError, AssertionError) as exc:
                    self.get_logger().error(f"Cannot convert channel {state['entry']['ipc_id']}: {exc}",
                                            throttle_duration_sec=5.0)
                    break
                msg.header.stamp = (ros_time(stamp_ns) if not sample["local_time"]
                                    else self.get_clock().now().to_msg())
                publisher.publish(msg)
                if self.tf_broadcaster is not None and sample["schema"] == "odometry":
                    self._broadcast(msg)

    def _broadcast(self, odom):
        t = TransformStamped()
        t.header = odom.header
        t.child_frame_id = odom.child_frame_id
        p = odom.pose.pose.position
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p.x, p.y, p.z
        t.transform.rotation = odom.pose.pose.orientation
        self.tf_broadcaster.sendTransform(t)

    def destroy_node(self):
        for state in self.streams.values():
            state["stream"].close()
        self.streams.clear()
        if self.writer is not None:
            self.writer.close()
        return super().destroy_node()



def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--shm-dir", default="/dev/shm")
    parser.add_argument("--poll-hz", type=float, default=200.0)
    parser.add_argument("--command-topic", default="/actuator_command",
                        help="ActuatorCommand topic forwarded to Godot ('' to disable)")
    parser.add_argument("--command-ipc-id", default="actuator_command")
    parser.add_argument("--truth-tf", action=argparse.BooleanOptionalAction, default=True,
                        help="broadcast odometry channels (ground truth) as TF frame -> child frame")
    return parser.parse_args(remove_ros_args(sys.argv)[1:] if argv is None else argv)


def main(argv=None):
    args = parse_args(argv)
    rclpy.init(args=None)
    node = ChannelBridge(args)
    try:
        spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
