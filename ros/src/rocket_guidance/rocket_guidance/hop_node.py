#!/usr/bin/env python3
"""Hop mission: lift off, coast to an apex over the pad, land with a hoverslam.

    ros2 launch rocket_bringup hop.launch.py apex_height_m:=100

Publishes GuidanceCommand (/guidance/command, 50 Hz) for rocket_control and
MissionStatus (/mission/status); logs every phase and the touchdown result, then exits.
Starts by itself once state and actuator telemetry arrive (after settle_s on the pad).
Logic: rocket_guidance.hop.
"""

import copy
import json
import math
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rocket_common.executor import spin

from nav_msgs.msg import Odometry
from rocket_interfaces.msg import ActuatorState, GuidanceCommand, MissionRequest, MissionStatus

from rocket_control.attitude_control import quaternion_from_rotation, state_from_messages
from rocket_guidance.hop import HopConfig, HopGuidance


class HopNode(Node):
    def __init__(self):
        super().__init__("hop_guidance", parameter_overrides=[Parameter("use_sim_time", value=True)])
        cfg = HopConfig()
        for name, default in vars(cfg).items():
            setattr(cfg, name, type(default)(self.declare_parameter(name, default).value))
        state_topic = self.declare_parameter("state_topic", "/ground_truth/odom").value
        # on_request: fly a hop for every hop MissionRequest from the Godot test campaign
        # (rocket/monte_carlo.gd) instead of once at start-up, and keep running
        self.on_request = bool(self.declare_parameter("on_request", False).value)
        self.cfg = cfg
        self.guidance = None if self.on_request else HopGuidance(cfg)
        self.request_id = None
        self.t_request = None
        self.odom = self.actuators = None
        self.logged = 0
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, state_topic, lambda m: setattr(self, "odom", m), best_effort)
        self.create_subscription(ActuatorState, "/actuator_state", lambda m: setattr(self, "actuators", m), best_effort)
        self.cmd_pub = self.create_publisher(GuidanceCommand, "/guidance/command", 10)
        self.status_pub = self.create_publisher(MissionStatus, "/mission/status", 10)
        if self.on_request:
            self.create_subscription(MissionRequest, "/mission/request", self._on_request, 10)
        self.create_timer(0.02, self._tick)
        self.finished = False
        self.get_logger().info(f"Hop to {cfg.apex_height_m:g} m; waiting for {state_topic} and /actuator_state")

    def _on_request(self, m):
        if m.request_id == self.request_id:
            return
        self.request_id = m.request_id
        if m.kind != MissionRequest.KIND_HOP:
            self.guidance = None
            return
        cfg = copy.copy(self.cfg)
        cfg.apex_height_m = float(m.target_up_m)
        self.guidance, self.logged, self.finished = HopGuidance(cfg), 0, False
        self.t_request = self.get_clock().now().nanoseconds * 1e-9
        self.get_logger().info(f"test run {m.run}: hop to {cfg.apex_height_m:g} m")

    def _tick(self):
        if self.odom is None or self.actuators is None or self.guidance is None:
            return
        if self.t_request is not None:
            # the estimator re-initialises on the request: fly on a fresh estimate only
            stamp = self.odom.header.stamp.sec + self.odom.header.stamp.nanosec * 1e-9
            if stamp < self.t_request + 1.0:
                return
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        state = state_from_messages(self.odom, self.actuators)
        sp = self.guidance.step(t, state)
        for when, text in self.guidance.events[self.logged:]:
            self.get_logger().info(f"[{when:7.2f} s] {text}")
        self.logged = len(self.guidance.events)

        msg = GuidanceCommand()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = "map"
        msg.mode, msg.engine_mask = sp.mode, sp.engine_mask
        msg.specific_force.x, msg.specific_force.y, msg.specific_force.z = (float(x) for x in sp.specific_force)
        if sp.attitude is not None:
            msg.attitude.x, msg.attitude.y, msg.attitude.z, msg.attitude.w = quaternion_from_rotation(sp.attitude)
        msg.max_tilt_rad = float(sp.max_tilt_rad)
        msg.legs_deploy = sp.legs_deploy
        self.cmd_pub.publish(msg)

        status = MissionStatus()
        status.header.stamp = now.to_msg()
        status.phase = self.guidance.phase
        status.phase_time_s = float(t - self.guidance.phase_t0)
        status.propellant_kg = float(state.lox_kg + state.rp1_kg)
        status.target_miss_m = math.nan
        status.detail = self.guidance.events[-1][1] if self.guidance.events else ""
        self.status_pub.publish(status)

        if self.guidance.done and not self.finished:
            self.finished = True
            self.get_logger().info("Result: " + json.dumps(self.guidance.result, default=float))
            if self.on_request:
                self.guidance = None                    # wait for the next request
                return
            raise SystemExit(0 if self.guidance.result.get("success") else 1)


def main(argv=None):
    rclpy.init(args=argv)
    node = HopNode()
    code = 0
    try:
        spin(node)
    except SystemExit as exc:
        code = int(exc.code or 0)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
