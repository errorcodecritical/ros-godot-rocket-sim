#!/usr/bin/env python3
"""Record every sensor stream of a running simulation into an analysis-friendly folder.

    pixi run record                      # 60 s of simulation time (default)
    pixi run record --duration 120 --label hover-test

Start it with the bridges (`pixi run sim`) running; Godot may start before or after.
Recording begins with the first /clock message and stops after `--duration`
seconds of *simulation* time (or on Ctrl-C). Output: recordings/<timestamp>[-label]/

    meta.json                 run info, topics, QoS, message counts, IPC registry snapshot
    clock.csv                 every /clock message
    imu/<topic>.csv           every Imu message (orientation, angular velocity, accel)
    camera/<topic>.csv        per-frame stats (size, channel means, saturation, frame hash)
    camera/<topic>/*.png      one full frame every --frame-every sim seconds
    camera/<topic>.json       first CameraInfo of each camera_info topic (+ message count in meta.json)
    lidar/<topic>.csv         per-scan stats (points, ranges, centroid, bbox)
    lidar/<topic>.npz         point snapshots every --scan-every sim seconds
    tf.csv                    every /tf and /tf_static transform
    joint_states.csv          every /joint_states entry (long format)
    actuator/<topic>.csv      every ActuatorCommand / ActuatorState (one column per value)
    sensors/<topic>.csv       every NavSatFix, TwistWithCovarianceStamped, FluidPressure, Range, Odometry
    godot_truth.csv           written by the TruthRecorder node in Godot: ground-truth pose,
    godot_meta.json           velocities, telemetry, sensor poses and joint angles per physics tick

All `*_ns` stamps are ROS (simulation) time; `recv_ns` is CLOCK_MONOTONIC at
reception. godot_truth.csv uses the same simulation-time base as /clock.
"""

import argparse
import csv
import hashlib
import json
import os
import re
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from rclpy.utilities import remove_ros_args
from rclpy.clock import Clock as RosClock
from rclpy.clock import ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, PointCloud2
from tf2_msgs.msg import TFMessage

from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import FluidPressure, NavSatFix, Range
from rocket_interfaces.msg import ActuatorCommand, ActuatorState, GuidanceCommand, MissionStatus

from rocket_common import vehicle
from godot_bridge.channel_bridge import command_values
from godot_bridge.ipc_registry import discover_ipc_entries
from rocket_sim_tools.paths import project_root, recordings_dir
from rocket_sim_tools.msg_decode import cloud_to_xyz, image_to_array, stamp_ns

REQUEST_PATH = Path("/dev/shm/ros2godot_record.json")

TYPES = {
    "sensor_msgs/msg/Imu": ("imu", Imu),
    "sensor_msgs/msg/Image": ("camera", Image),
    "sensor_msgs/msg/PointCloud2": ("lidar", PointCloud2),
    "rosgraph_msgs/msg/Clock": ("clock", Clock),
    "tf2_msgs/msg/TFMessage": ("tf", TFMessage),
    "sensor_msgs/msg/JointState": ("joint_states", JointState),
    "sensor_msgs/msg/CameraInfo": ("camera_info", CameraInfo),
    "rocket_interfaces/msg/ActuatorCommand": ("actuator_command", ActuatorCommand),
    "rocket_interfaces/msg/ActuatorState": ("actuator_state", ActuatorState),
    "sensor_msgs/msg/NavSatFix": ("navsatfix", NavSatFix),
    "geometry_msgs/msg/TwistWithCovarianceStamped": ("twist", TwistWithCovarianceStamped),
    "sensor_msgs/msg/FluidPressure": ("fluid_pressure", FluidPressure),
    "sensor_msgs/msg/Range": ("range", Range),
    "nav_msgs/msg/Odometry": ("odometry", Odometry),
    "rocket_interfaces/msg/GuidanceCommand": ("guidance", GuidanceCommand),
    "rocket_interfaces/msg/MissionStatus": ("mission_status", MissionStatus),
}


def topic_slug(topic):
    return re.sub(r"[^A-Za-z0-9_-]+", "_", topic.strip("/")) or "root"


class CsvSink:
    def __init__(self, path, header):
        path.parent.mkdir(parents=True, exist_ok=True)
        self.file = open(path, "w", newline="", buffering=1 << 20)
        self.writer = csv.writer(self.file)
        self.writer.writerow(header)
        self.rows = 0

    def write(self, row):
        self.writer.writerow(row)
        self.rows += 1

    def close(self):
        self.file.close()


class Recorder(Node):
    def __init__(self, args, out_dir):
        super().__init__(
            "sensor_recorder",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.args = args
        self.out = out_dir
        self.session = out_dir.name
        self.steady = RosClock(clock_type=ClockType.STEADY_TIME)
        self.subs = {}          # topic -> info dict
        self.sinks = {}         # key -> CsvSink
        self.started_wall = time.time()
        self.sim_start_ns = None
        self.sim_last_ns = None
        self.sim_last_advance_wall = None
        self.done = False
        self.last_frame_save = {}
        self.last_scan_save = {}
        self.scan_snapshots = {}
        self.prev_image_hash = {}

        self._write_request()
        self.create_timer(1.0, self._write_request, clock=self.steady)
        self.create_timer(0.5, self._discover, clock=self.steady)
        self.create_timer(0.5, self._check_done, clock=self.steady)
        self._discover()
        self.get_logger().info(
            f"Recording to {self.out} — waiting for /clock (start Godot if it isn't running)")

    # ------------------------------------------------------------------ control
    def _write_request(self):
        if self.done:
            return
        payload = {"session": self.session, "dir": str(self.out), "heartbeat": time.time()}
        tmp = REQUEST_PATH.with_suffix(".tmp")
        tmp.write_text(json.dumps(payload))
        os.replace(tmp, REQUEST_PATH)

    def _check_done(self):
        if self.done:
            return
        if self.sim_start_ns is not None and self.sim_last_ns is not None:
            elapsed = (self.sim_last_ns - self.sim_start_ns) * 1e-9
            if elapsed >= self.args.duration:
                self.get_logger().info(f"Recorded {elapsed:.1f} s of simulation time")
                self.done = True
        if (self.sim_last_advance_wall is not None
                and time.time() - self.sim_last_advance_wall > self.args.stall_timeout):
            elapsed = (self.sim_last_ns - self.sim_start_ns) * 1e-9
            self.get_logger().warning(
                f"/clock stopped advancing for {self.args.stall_timeout:.0f} s (Godot stopped or paused) — "
                f"finishing with {elapsed:.1f} s of simulation time")
            self.done = True
        if time.time() - self.started_wall > self.args.max_wall:
            self.get_logger().warning(f"Stopping after --max-wall {self.args.max_wall:.0f} s")
            self.done = True

    def in_window(self):
        return self.sim_start_ns is not None and not self.done

    # ---------------------------------------------------------------- discovery
    def _qos_for(self, topic, kind):
        infos = self.get_publishers_info_by_topic(topic)
        if not infos:
            return None
        reliable = all(i.qos_profile.reliability == ReliabilityPolicy.RELIABLE for i in infos)
        transient = any(i.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for i in infos)
        return QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=200 if kind in ("imu", "clock", "tf", "joint_states", "actuator_command", "actuator_state",
                                       "navsatfix", "twist", "fluid_pressure", "range", "odometry",
                                       "guidance", "mission_status") else 20,
            reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL if transient else DurabilityPolicy.VOLATILE,
        ), infos

    def _discover(self):
        if self.done:
            return
        for topic, types in self.get_topic_names_and_types():
            if topic in self.subs:
                continue
            match = next((TYPES[t] for t in types if t in TYPES), None)
            if match is None:
                continue
            kind, msg_type = match
            if kind == "clock" and topic != "/clock":
                continue
            qos_info = self._qos_for(topic, kind)
            if qos_info is None:
                continue
            qos, infos = qos_info
            handler = getattr(self, f"_on_{kind}")
            self.subs[topic] = {
                "kind": kind,
                "type": next(t for t in types if t in TYPES),
                "reliability": qos.reliability.name,
                "durability": qos.durability.name,
                "publishers": [i.node_name for i in infos],
                "count": 0, "first_stamp_ns": None, "last_stamp_ns": None,
                "sub": self.create_subscription(
                    msg_type, topic, lambda m, t=topic, h=handler: h(t, m), qos),
            }
            self.get_logger().info(f"Recording {kind} {topic} ({qos.reliability.name})")

    def _count(self, topic, stamp):
        info = self.subs[topic]
        info["count"] += 1
        if stamp is not None:
            if info["first_stamp_ns"] is None:
                info["first_stamp_ns"] = stamp
            info["last_stamp_ns"] = stamp

    def _sink(self, key, path, header):
        sink = self.sinks.get(key)
        if sink is None:
            sink = self.sinks[key] = CsvSink(self.out / path, header)
        return sink

    # ---------------------------------------------------------------- handlers
    def _on_clock(self, topic, msg):
        sim = stamp_ns(msg.clock)
        if not self.done:
            if self.sim_start_ns is None:
                self.sim_start_ns = sim
                self.get_logger().info(
                    f"/clock running — recording {self.args.duration:.0f} s of sim time")
            elif self.sim_last_ns is not None and sim < self.sim_last_ns:
                self.get_logger().warning("/clock went backwards (Godot restarted?)")
            if self.sim_last_ns is None or sim > self.sim_last_ns:
                self.sim_last_advance_wall = time.time()
            self.sim_last_ns = sim
        if not self.in_window():
            return
        self._count(topic, sim)
        self._sink("clock", "clock.csv", ["recv_ns", "sim_ns"]).write(
            [time.monotonic_ns(), sim])

    def _on_imu(self, topic, msg):
        if not self.in_window():
            return
        stamp = stamp_ns(msg.header.stamp)
        self._count(topic, stamp)
        o, w, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
        self._sink(topic, f"imu/{topic_slug(topic)}.csv", [
            "recv_ns", "stamp_ns", "frame_id", "qx", "qy", "qz", "qw",
            "wx", "wy", "wz", "ax", "ay", "az",
            "orientation_cov0", "angular_velocity_cov0", "linear_acceleration_cov0",
        ]).write([
            time.monotonic_ns(), stamp, msg.header.frame_id, o.x, o.y, o.z, o.w,
            w.x, w.y, w.z, a.x, a.y, a.z,
            msg.orientation_covariance[0], msg.angular_velocity_covariance[0],
            msg.linear_acceleration_covariance[0],
        ])

    def _on_camera(self, topic, msg):
        if not self.in_window():
            return
        stamp = stamp_ns(msg.header.stamp)
        self._count(topic, stamp)
        digest = hashlib.blake2b(bytes(msg.data), digest_size=8).hexdigest()
        repeated = int(self.prev_image_hash.get(topic) == digest)
        self.prev_image_hash[topic] = digest
        image = image_to_array(msg)
        stats = [""] * 7
        if image is not None:
            sample = image[::4, ::4].astype(np.float32)
            rgb = sample if sample.ndim == 2 else sample[..., :3]
            luma = rgb if rgb.ndim == 2 else rgb @ np.array([0.299, 0.587, 0.114], np.float32)
            means = [rgb.mean()] * 3 if rgb.ndim == 2 else list(rgb.reshape(-1, 3).mean(axis=0))
            stats = [*(round(float(m), 2) for m in means), round(float(luma.std()), 2),
                     round(float((luma < 5).mean()), 4), round(float((luma > 250).mean()), 4),
                     round(float(np.abs(np.diff(luma, axis=1)).mean()), 3)]
        self._sink(topic, f"camera/{topic_slug(topic)}.csv", [
            "recv_ns", "stamp_ns", "frame_id", "width", "height", "encoding", "step",
            "mean_r", "mean_g", "mean_b", "luma_std", "frac_black", "frac_saturated",
            "edge_energy", "data_hash", "repeat_of_previous",
        ]).write([time.monotonic_ns(), stamp, msg.header.frame_id, msg.width, msg.height,
                  msg.encoding, msg.step, *stats, digest, repeated])

        last = self.last_frame_save.get(topic)
        if image is not None and (last is None or stamp - last >= self.args.frame_every * 1e9):
            self.last_frame_save[topic] = stamp
            from PIL import Image as PilImage
            folder = self.out / "camera" / topic_slug(topic)
            folder.mkdir(parents=True, exist_ok=True)
            PilImage.fromarray(image).save(folder / f"{stamp}.png")

    def _on_camera_info(self, topic, msg):
        if not self.in_window():
            return
        self._count(topic, stamp_ns(msg.header.stamp))
        path = self.out / "camera" / f"{topic_slug(topic)}.json"
        if not path.exists():
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps({
                "topic": topic, "frame_id": msg.header.frame_id, "stamp_ns": stamp_ns(msg.header.stamp),
                "width": msg.width, "height": msg.height, "distortion_model": msg.distortion_model,
                "d": list(msg.d), "k": list(msg.k), "r": list(msg.r), "p": list(msg.p),
            }, indent=2))

    def _on_lidar(self, topic, msg):
        if not self.in_window():
            return
        stamp = stamp_ns(msg.header.stamp)
        self._count(topic, stamp)
        xyz = cloud_to_xyz(msg)
        row = [time.monotonic_ns(), stamp, msg.header.frame_id, msg.width * msg.height]
        if xyz is None or len(xyz) == 0:
            row += [0 if xyz is not None else ""] + [""] * 12
        else:
            ranges = np.linalg.norm(xyz, axis=1)
            row += [len(xyz), float(ranges.min()), float(ranges.max()), float(ranges.mean()),
                    *map(float, xyz.mean(axis=0)), *map(float, xyz.min(axis=0)),
                    *map(float, xyz.max(axis=0))]
        self._sink(topic, f"lidar/{topic_slug(topic)}.csv", [
            "recv_ns", "stamp_ns", "frame_id", "points", "finite_points",
            "range_min", "range_max", "range_mean", "cx", "cy", "cz",
            "min_x", "min_y", "min_z", "max_x", "max_y", "max_z",
        ]).write(row)
        last = self.last_scan_save.get(topic)
        if xyz is not None and (last is None or stamp - last >= self.args.scan_every * 1e9):
            self.last_scan_save[topic] = stamp
            self.scan_snapshots.setdefault(topic, {})[f"t{stamp}"] = xyz

    def _on_tf(self, topic, msg):
        recv = time.monotonic_ns()
        # Static transforms arrive once (transient local); keep them even before /clock starts.
        if not self.in_window() and not (topic == "/tf_static" and not self.done):
            return
        sink = self._sink("tf", "tf.csv", [
            "recv_ns", "topic", "stamp_ns", "parent", "child",
            "tx", "ty", "tz", "qx", "qy", "qz", "qw"])
        for t in msg.transforms:
            stamp = stamp_ns(t.header.stamp)
            self._count(topic, stamp)
            tr, q = t.transform.translation, t.transform.rotation
            sink.write([recv, topic, stamp, t.header.frame_id, t.child_frame_id,
                        tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w])

    def _on_joint_states(self, topic, msg):
        if not self.in_window():
            return
        stamp = stamp_ns(msg.header.stamp)
        self._count(topic, stamp)
        recv = time.monotonic_ns()
        sink = self._sink("joint_states", "joint_states.csv",
                          ["recv_ns", "stamp_ns", "name", "position", "velocity", "effort"])
        for i, name in enumerate(msg.name):
            sink.write([recv, stamp, name,
                        msg.position[i] if i < len(msg.position) else "",
                        msg.velocity[i] if i < len(msg.velocity) else "",
                        msg.effort[i] if i < len(msg.effort) else ""])

    def _on_actuator_command(self, topic, msg):
        if not self.in_window():
            return
        stamp = stamp_ns(msg.header.stamp)
        self._count(topic, stamp)
        sink = self._sink(f"actuator:{topic}", f"actuator/{topic_slug(topic)}.csv",
                          ["recv_ns", "stamp_ns"] + [n.replace("/", ".") for n in vehicle.COMMAND_NAMES])
        try:
            values = command_values(msg)
        except ValueError:
            return
        sink.write([time.monotonic_ns(), stamp, *values])

    def _on_actuator_state(self, topic, msg):
        if not self.in_window():
            return
        stamp = stamp_ns(msg.header.stamp)
        self._count(topic, stamp)
        sink = self._sink(f"actuator:{topic}", f"actuator/{topic_slug(topic)}.csv",
                          ["recv_ns", "stamp_ns"] + [n.replace("/", ".") for n in vehicle.STATE_NAMES])
        values = ([*msg.engine_state, *msg.engine_throttle, *msg.engine_thrust_n, *msg.engine_ignitions_left,
                   *msg.rcs_duty, int(msg.legs_deployed),
                   msg.lox_kg, msg.rp1_kg, msg.rcs_gas_kg, msg.command_age_s, int(msg.command_timed_out)])
        sink.write([time.monotonic_ns(), stamp, *values])

    def _sensor_row(self, topic, msg, header, values):
        if not self.in_window():
            return
        stamp = stamp_ns(msg.header.stamp)
        self._count(topic, stamp)
        sink = self._sink(f"sensors:{topic}", f"sensors/{topic_slug(topic)}.csv",
                          ["recv_ns", "stamp_ns", "frame_id"] + header)
        sink.write([time.monotonic_ns(), stamp, msg.header.frame_id, *values])

    def _on_navsatfix(self, topic, msg):
        c = msg.position_covariance
        self._sensor_row(topic, msg, ["latitude_deg", "longitude_deg", "altitude_m", "var_e", "var_n", "var_u",
                                      "status"],
                         [repr(msg.latitude), repr(msg.longitude), msg.altitude, c[0], c[4], c[8], msg.status.status])

    def _on_twist(self, topic, msg):
        v = msg.twist.twist.linear
        self._sensor_row(topic, msg, ["vx", "vy", "vz", "variance"], [v.x, v.y, v.z, msg.twist.covariance[0]])

    def _on_fluid_pressure(self, topic, msg):
        self._sensor_row(topic, msg, ["pressure_pa", "variance"], [msg.fluid_pressure, msg.variance])

    def _on_range(self, topic, msg):
        self._sensor_row(topic, msg, ["range_m", "min_range_m", "max_range_m"],
                         [msg.range, msg.min_range, msg.max_range])

    def _on_odometry(self, topic, msg):
        p, q, t = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        self._sensor_row(topic, msg, ["child_frame_id", "x", "y", "z", "qx", "qy", "qz", "qw",
                                      "vx", "vy", "vz", "wx", "wy", "wz"],
                         [msg.child_frame_id, p.x, p.y, p.z, q.x, q.y, q.z, q.w, t.linear.x, t.linear.y,
                          t.linear.z, t.angular.x, t.angular.y, t.angular.z])

    def _on_guidance(self, topic, msg):
        f, q = msg.specific_force, msg.attitude
        self._sensor_row(topic, msg, ["mode", "engine_mask", "fx", "fy", "fz", "qx", "qy", "qz", "qw",
                                      "max_tilt_rad", "legs_deploy"],
                         [msg.mode, msg.engine_mask, f.x, f.y, f.z, q.x, q.y, q.z, q.w, msg.max_tilt_rad,
                          int(msg.legs_deploy)])

    def _on_mission_status(self, topic, msg):
        self._sensor_row(topic, msg, ["phase", "phase_time_s", "propellant_kg", "target_miss_m", "detail"],
                         [msg.phase, msg.phase_time_s, msg.propellant_kg, msg.target_miss_m, msg.detail])

    # ----------------------------------------------------------------- finish
    def finish(self):
        self.done = True
        try:
            REQUEST_PATH.unlink()
        except FileNotFoundError:
            pass
        for sink in self.sinks.values():
            sink.close()
        for topic, scans in self.scan_snapshots.items():
            np.savez_compressed(self.out / "lidar" / f"{topic_slug(topic)}.npz", **scans)
        try:
            # Keys are (session, ipc_id) tuples, which JSON cannot represent.
            registry = list(discover_ipc_entries(self.args.shm_dir).values())
        except Exception as exc:  # registry is informative only
            registry = {"error": str(exc)}
        try:
            commit = subprocess.run(["git", "-C", str(project_root()), "rev-parse", "HEAD"],
                                    capture_output=True, text=True, timeout=5).stdout.strip()
        except Exception:
            commit = ""
        meta = {
            "session": self.session,
            "args": vars(self.args),
            "git_commit": commit,
            "rmw": os.environ.get("RMW_IMPLEMENTATION", ""),
            "wall_start": datetime.fromtimestamp(self.started_wall).isoformat(),
            "wall_seconds": round(time.time() - self.started_wall, 2),
            "sim_start_ns": self.sim_start_ns,
            "sim_end_ns": self.sim_last_ns,
            "topics": {t: {k: v for k, v in info.items() if k != "sub"}
                       for t, info in sorted(self.subs.items())},
            "csv_rows": {k: s.rows for k, s in self.sinks.items()},
            "ipc_registry": registry,
        }
        try:
            text = json.dumps(meta, indent=2, default=str)
        except (TypeError, ValueError) as exc:
            meta["ipc_registry"] = {"error": f"not serialisable: {exc}"}
            text = json.dumps(meta, indent=2, default=str)
        (self.out / "meta.json").write_text(text)
        return meta


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--duration", type=float, default=60.0,
                        help="simulation seconds to record after /clock starts (default: 60)")
    parser.add_argument("--label", default="", help="suffix for the output folder name")
    parser.add_argument("--out", default=str(recordings_dir()),
                        help="parent folder for recordings (default: <project>/recordings)")
    parser.add_argument("--frame-every", type=float, default=1.0,
                        help="save one PNG per camera every N sim seconds (default: 1)")
    parser.add_argument("--scan-every", type=float, default=1.0,
                        help="save one LiDAR scan every N sim seconds (default: 1)")
    parser.add_argument("--max-wall", type=float, default=None,
                        help="hard wall-clock limit in seconds (default: 5 x duration + 120)")
    parser.add_argument("--stall-timeout", type=float, default=5.0,
                        help="finish early when /clock has not advanced for N wall seconds (default: 5)")
    parser.add_argument("--shm-dir", default="/dev/shm")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:] if argv is None else argv)
    if args.duration <= 0:
        parser.error("--duration must be positive")
    if args.max_wall is None:
        args.max_wall = 5 * args.duration + 120
    return args


def main(argv=None):
    args = parse_args(argv)
    name = datetime.now().strftime("%Y%m%d-%H%M%S")
    if args.label:
        name += "-" + re.sub(r"[^A-Za-z0-9_-]+", "_", args.label)
    parent = Path(args.out).resolve()
    parent.mkdir(parents=True, exist_ok=True)
    (parent / ".gdignore").touch()   # keep the Godot editor out of recordings
    out_dir = parent / name
    out_dir.mkdir()

    rclpy.init(args=None)
    node = Recorder(args, out_dir)
    stop = {"flag": False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(flag=True))
    signal.signal(signal.SIGTERM, lambda *_: stop.update(flag=True))
    try:
        while not stop["flag"] and not node.done and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
        if stop["flag"]:
            node.get_logger().info("Interrupted — writing what was recorded")
        # Give the Godot TruthRecorder a moment to notice the request is gone.
        meta = node.finish()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    print(f"\nRecording saved to {out_dir}")
    for topic, info in meta["topics"].items():
        span = ""
        if info["first_stamp_ns"] is not None and info["last_stamp_ns"] is not None:
            secs = (info["last_stamp_ns"] - info["first_stamp_ns"]) * 1e-9
            span = f"  {secs:6.1f} s" + (f"  {info['count'] / secs:7.1f} Hz" if secs > 0 else "")
        print(f"  {info['kind']:12s} {topic:40s} {info['count']:7d} msgs{span}")
    truth = out_dir / "godot_truth.csv"
    time.sleep(1.5)
    print("  godot truth  " + (f"{truth.name} written" if truth.exists() else
                               "MISSING — is the TruthRecorder node in the running scene?"))


if __name__ == "__main__":
    sys.exit(main())
