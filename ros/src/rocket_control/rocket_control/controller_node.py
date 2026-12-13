#!/usr/bin/env python3
"""Attitude and thrust controller: GuidanceCommand + state -> ActuatorCommand at 100 Hz.

    ros2 run rocket_control controller --ros-args -p state_topic:=/ground_truth/odom

State comes from nav_msgs/Odometry (ground truth until the estimator exists) and the
vehicle's own telemetry (/actuator_state: propellant for the mass model, centre-engine
thrust for the gimbal authority). Without a fresh GuidanceCommand (guidance_timeout_s of
sim time) the controller stops commanding, and the actuators' timeout makes the vehicle
safe (engines off). Control law: rocket_control.attitude_control.
"""

import sys

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rocket_common.executor import spin

from nav_msgs.msg import Odometry
from rocket_interfaces.msg import ActuatorCommand, ActuatorState, GuidanceCommand

from rocket_control.attitude_control import (AttitudeController, Gains, GuidanceSetpoint,
                                             rotation_from_quaternion, state_from_messages)


class ControllerNode(Node):
    def __init__(self):
        super().__init__("rocket_controller", parameter_overrides=[Parameter("use_sim_time", value=True)])
        p = self.declare_parameter
        self.state_topic = p("state_topic", "/ground_truth/odom").value
        rate = p("rate_hz", 100.0).value
        self.guidance_timeout = p("guidance_timeout_s", 0.3).value
        gains = Gains(pitch_omega=p("pitch_omega", Gains.pitch_omega).value,
                      pitch_zeta=p("pitch_zeta", Gains.pitch_zeta).value,
                      roll_omega=p("roll_omega", Gains.roll_omega).value,
                      roll_zeta=p("roll_zeta", Gains.roll_zeta).value)
        self.controller = AttitudeController(gains, msl_origin_m=p("msl_origin_m", 3.0).value)
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.odom = self.actuators = self.guidance = None
        self.guidance_ns = 0
        self.create_subscription(Odometry, self.state_topic, lambda m: setattr(self, "odom", m), best_effort)
        self.create_subscription(ActuatorState, "/actuator_state", lambda m: setattr(self, "actuators", m), best_effort)
        self.create_subscription(GuidanceCommand, "/guidance/command", self._on_guidance, 10)
        self.pub = self.create_publisher(ActuatorCommand, "/actuator_command", 10)
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(f"Controlling from {self.state_topic} at {rate:g} Hz")

    def _on_guidance(self, msg):
        self.guidance = msg
        self.guidance_ns = self.get_clock().now().nanoseconds

    def _tick(self):
        now = self.get_clock().now()
        if self.odom is None or self.actuators is None or self.guidance is None:
            return
        if (now.nanoseconds - self.guidance_ns) * 1e-9 > self.guidance_timeout:
            self.get_logger().warning("No fresh guidance command; not commanding", throttle_duration_sec=5.0)
            return
        g = self.guidance
        q = g.attitude
        attitude = rotation_from_quaternion(q.x, q.y, q.z, q.w) if (q.x, q.y, q.z, q.w) != (0, 0, 0, 0) else None
        setpoint = GuidanceSetpoint(mode=g.mode, engine_mask=g.engine_mask,
                                    specific_force=np.array([g.specific_force.x, g.specific_force.y, g.specific_force.z]),
                                    attitude=attitude, max_tilt_rad=g.max_tilt_rad, legs_deploy=g.legs_deploy)
        out = self.controller.step(state_from_messages(self.odom, self.actuators), setpoint)
        cmd = ActuatorCommand()
        cmd.header.stamp = now.to_msg()
        cmd.engine_throttle = out["engine_throttle"]
        cmd.gimbal_x, cmd.gimbal_y = out["gimbal_x"], out["gimbal_y"]
        cmd.grid_fin = out["grid_fin"]
        cmd.rcs = out["rcs"]
        cmd.legs_deploy = out["legs_deploy"]
        self.pub.publish(cmd)
        d = self.controller.diagnostics
        if d.get("throttle_saturation"):
            self.get_logger().info(f"throttle saturated {d['throttle_saturation']}", throttle_duration_sec=2.0)


def main(argv=None):
    rclpy.init(args=argv)
    node = ControllerNode()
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
