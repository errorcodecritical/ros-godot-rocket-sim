#!/usr/bin/env python3
"""ROS 2 wrapper of the ESKF (rocket_estimation.eskf): sensors in, /odometry/filtered out.

Inputs (sim time): IMU (default /imu_a/data, drives the filter and the output rate),
GNSS fixes /gnss/primary/fix and /gnss/secondary/fix, GNSS velocity /gnss/primary/vel,
the pad-marker pose /pad/pose (rocket_perception pad_pose),
/baro/pressure, and the range sensors /radar_altimeter/range, /rangefinder/down_a/range,
/rangefinder/down_b/range. Sensor lever arms come from the rocket_description URDF and
the map frame from rocket_bringup/config/site.yaml.

Output: nav_msgs/Odometry of base_link in map (same convention as /ground_truth/odom:
pose in map, twist in base_link) with the filter's covariance, so the flight software
flies on it with `state_topic:=/odometry/filtered`. No TF is published (Godot's ground
truth owns map -> base_link).

Start-up (pad alignment): the filter starts at the first IMU sample after a GNSS fix,
with the attitude the vehicle reports on the pad (the known launch attitude).
"""

import math
import sys
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rocket_interfaces.msg import MissionRequest
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rocket_common.executor import spin
from sensor_msgs.msg import FluidPressure, Imu, NavSatFix, Range

from rocket_common.geo import LocalFrame
from rocket_estimation.eskf import Eskf, EskfConfig
from rocket_estimation.replay import RANGE_NOISE, SensorSetup, quat_to_R


def stamp_s(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def quat_from_R(R):
    tr = float(np.trace(R))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2.0
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return tuple(q)


class EstimatorNode(Node):
    def __init__(self):
        super().__init__("state_estimator", parameter_overrides=[Parameter("use_sim_time", value=True)])
        p = self.declare_parameter
        imu_topic = p("imu_topic", "/imu_a/data").value
        self.out_topic = p("output_topic", "/odometry/filtered").value
        share = Path(get_package_share_directory("rocket_bringup"))
        site = yaml.safe_load((share / "config" / "site.yaml").read_text())["site"]
        self.frame = LocalFrame.from_site(site)
        urdf = Path(get_package_share_directory("rocket_description")) / "urdf" / "rocket_lander.urdf"
        self.setup = SensorSetup(urdf)
        self.msl = float(site["msl_height_m"])
        # Godot's physics rate: the filter integrates the IMU through the same sub-steps
        self.physics_dt = 1.0 / float(p("physics_rate_hz", 300.0).value)
        self.ekf = self._new_filter()
        self.first_fix = None
        self.request_id = None

        be = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Imu, imu_topic, self.on_imu, be)
        self.create_subscription(NavSatFix, "/gnss/primary/fix", lambda m: self.on_fix(m, 0), be)
        self.create_subscription(NavSatFix, "/gnss/secondary/fix", lambda m: self.on_fix(m, 1), be)
        self.create_subscription(TwistWithCovarianceStamped, "/gnss/primary/vel", self.on_vel, be)
        self.create_subscription(FluidPressure, "/baro/pressure", self.on_baro, be)
        for key, topic in (("radar", "/radar_altimeter/range"), ("range_a", "/rangefinder/down_a/range"),
                           ("range_b", "/rangefinder/down_b/range")):
            self.create_subscription(Range, topic, lambda m, k=key: self.on_range(m, k), be)
        self.create_subscription(PoseWithCovarianceStamped, "/pad/pose", self.on_pad, 10)
        # Godot test campaign: the vehicle was put back on the pad -> start the filter afresh
        self.create_subscription(MissionRequest, "/mission/request", self.on_request, 10)
        self.pub = self.create_publisher(Odometry, self.out_topic, 10)
        self.create_timer(5.0, self.report)
        self.get_logger().info(f"ESKF on {imu_topic}, publishing {self.out_topic}; waiting for a GNSS fix")

    def _new_filter(self):
        return Eskf(EskfConfig(msl_origin_m=self.msl, physics_dt=self.physics_dt), imu_lever=self.setup.imu)

    # ------------------------------------------------------------------ inputs
    def on_request(self, m):
        if m.request_id == self.request_id:
            return
        first = self.request_id is None
        self.request_id = m.request_id
        if first and not self.ekf.initialized:
            return
        self.ekf = self._new_filter()
        self.first_fix = None
        self.get_logger().info(f"campaign run {m.run}: vehicle reset on the pad, re-initialising")

    def on_imu(self, m):
        t = stamp_s(m)
        if not self.ekf.initialized:
            if self.first_fix is None:
                return
            R0 = quat_to_R(m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w)
            self.ekf.initialize(t, R0, self.first_fix - R0 @ self.setup.gnss_primary)
            self.get_logger().info(f"initialised on the pad at {self.first_fix.round(2)} (GNSS antenna)")
            return
        self.ekf.predict(t, (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z),
                         (m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))
        self.publish(m.header.stamp)

    def on_fix(self, m, receiver):
        if m.status.status < 0 or not np.isfinite(m.latitude):
            return
        enu = np.array(self.frame.geodetic_to_enu(m.latitude, m.longitude, m.altitude))
        if receiver == 0 and self.first_fix is None:
            self.first_fix = enu
        lever = self.setup.gnss_primary if receiver == 0 else self.setup.gnss_secondary
        self.ekf.update_gnss_position(enu, lever, receiver, t=stamp_s(m))

    def on_vel(self, m):
        v = m.twist.twist.linear
        self.ekf.update_gnss_velocity((v.x, v.y, v.z), self.setup.gnss_primary, t=stamp_s(m))

    def on_baro(self, m):
        self.ekf.update_baro(m.fluid_pressure, self.setup.baro, t=stamp_s(m))

    def on_pad(self, m):
        # a camera frame can lag the physics state: grow the error with speed
        p = m.pose.pose.position
        speed = float(np.linalg.norm(self.ekf.v))
        sigma = math.sqrt(max(m.pose.covariance[0], 1e-4)) + 0.02 * speed
        self.ekf.update_pad_position((p.x, p.y, p.z), sigma, t=stamp_s(m))

    def on_range(self, m, key):
        lever, beam = self.setup.ranges[key]
        self.ekf.update_range(m.range, lever, beam, m.max_range, *RANGE_NOISE[key], t=stamp_s(m))

    # ------------------------------------------------------------------ output
    def publish(self, stamp):
        p, v, R, w = self.ekf.base_state()
        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = "map"
        o.child_frame_id = "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = (float(x) for x in p)
        q = quat_from_R(R)
        o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
        vb = R.T @ v
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = (float(x) for x in vb)
        o.twist.twist.angular.x, o.twist.twist.angular.y, o.twist.twist.angular.z = (float(x) for x in w)
        P = self.ekf.P
        cov = np.zeros((6, 6))
        cov[0:3, 0:3] = P[0:3, 0:3]
        cov[3:6, 3:6] = P[6:9, 6:9]
        o.pose.covariance = [float(x) for x in cov.ravel()]
        tw = np.zeros((6, 6))
        tw[0:3, 0:3] = R.T @ P[3:6, 3:6] @ R
        tw[3:6, 3:6] = np.eye(3) * self.ekf.cfg.gyro_noise ** 2
        o.twist.covariance = [float(x) for x in tw.ravel()]
        self.pub.publish(o)

    def report(self):
        if not self.ekf.initialized:
            return
        s = self.ekf.sigmas()
        st = ", ".join(f"{k} {a}/{n}" for k, (a, n) in self.ekf.stats.items())
        self.get_logger().info(f"1-sigma position {np.round(s['pos'], 2)} m, attitude "
                               f"{np.round(np.degrees(s['att']), 2)} deg; updates accepted/offered: {st}")


def main(argv=None):
    rclpy.init(args=argv)
    node = EstimatorNode()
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
