#!/usr/bin/env python3
"""Play a scripted rocket_interfaces/ActuatorCommand profile (replaces throttle_test.gd).

    pixi run actuator-test                     # "surfaces" profile, then stop
    pixi run actuator-test --profile static_fire

Profiles (times in simulation seconds from the first /clock message):
  surfaces     gimbal steps and a sine sweep, grid-fin steps (all fins, then each fin
               to a different angle), RCS pulses at several duties (one below the
               minimum impulse bit). Main engines stay off; safe on the pad.
  static_fire  centre engine lit twice for 0.55 s, then outer_px once: long enough to
               see ignition delay, spool-up, shutdown tail-off and the ignition count,
               short enough that thrust never exceeds the vehicle's weight.
Publishing stops at the end of the profile, so the command timeout can be checked too.
Record with `pixi run record` alongside, then `pixi run check actuators`.
"""

import argparse
import math
import sys

import rclpy
from rclpy.utilities import remove_ros_args
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter

from rocket_interfaces.msg import ActuatorCommand

from rocket_common import vehicle

GIMBAL = 0.0873
FIN = 0.5236


def surfaces(t, cmd):
    if 1.0 <= t < 2.5:
        cmd.gimbal_x = GIMBAL
    elif 2.5 <= t < 4.0:
        cmd.gimbal_x = -GIMBAL
    if 4.0 <= t < 8.0:
        cmd.gimbal_y = 0.06 * math.sin(2 * math.pi * 0.5 * (t - 4.0))
    if 8.0 <= t < 9.5:
        cmd.grid_fin = [FIN] * 4
    elif 9.5 <= t < 11.0:
        cmd.grid_fin = [-FIN] * 4
    elif 11.0 <= t < 13.0:
        cmd.grid_fin = [0.4, -0.2, 0.1, -0.4]
    if 13.0 <= t < 15.0:
        cmd.rcs[vehicle.RCS.index("pitchyaw_px")] = 0.5
    elif 15.0 <= t < 16.0:
        cmd.rcs[vehicle.RCS.index("roll_cw_a")] = 0.1        # below the minimum impulse bit
    elif 16.0 <= t < 18.0:
        cmd.rcs[vehicle.RCS.index("roll_cw_a")] = 0.3
        cmd.rcs[vehicle.RCS.index("roll_cw_b")] = 0.3
    return t < 19.0


def static_fire(t, cmd):
    center, outer = vehicle.ENGINES.index("center"), vehicle.ENGINES.index("outer_px")
    if 1.0 <= t < 1.55 or 4.0 <= t < 4.55:
        cmd.engine_throttle[center] = 0.4
    if 7.0 <= t < 7.55:
        cmd.engine_throttle[outer] = 0.4
    return t < 9.0


PROFILES = {"surfaces": surfaces, "static_fire": static_fire}


class ActuatorTest(Node):
    def __init__(self, args):
        super().__init__("actuator_test", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.profile = PROFILES[args.profile]
        self.name = args.profile
        self.pub = self.create_publisher(ActuatorCommand, args.topic, 10)
        self.start_ns = None
        self.finished = False
        self.create_timer(1.0 / args.rate_hz, self._tick)
        self.get_logger().info(f"Profile '{args.profile}' starts with the simulation clock")

    def _tick(self):
        now = self.get_clock().now()
        if now.nanoseconds == 0:          # no /clock yet
            return
        if self.start_ns is None:
            self.start_ns = now.nanoseconds
        t = (now.nanoseconds - self.start_ns) * 1e-9
        cmd = ActuatorCommand()
        cmd.header.stamp = now.to_msg()
        if not self.profile(t, cmd):
            if not self.finished:
                self.finished = True
                self.get_logger().info(f"Profile '{self.name}' done at t={t:.1f} s; no more commands")
            return
        self.pub.publish(cmd)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--profile", choices=sorted(PROFILES), default="surfaces")
    parser.add_argument("--topic", default="/actuator_command")
    parser.add_argument("--rate-hz", type=float, default=50.0)
    return parser.parse_args(remove_ros_args(sys.argv)[1:] if argv is None else argv)


def main(argv=None):
    args = parse_args(argv)
    rclpy.init(args=None)
    node = ActuatorTest(args)
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
