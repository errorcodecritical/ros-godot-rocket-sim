#!/usr/bin/env python3
"""ROS 2 action server for the full mission (rocket_interfaces/action/FlyMission).

One goal at a time. The guidance (rocket_guidance.mission, ROS-free) is stepped by a 50 Hz
timer on sim time; the action's execute callback only waits for it to finish. A goal is
rejected if another one is flying or if it lies outside what the vehicle can fly
(mission.check_envelope). Cancelling a goal in flight does not stop the vehicle in the air:
the guidance gives up on the target and flies home (abort_to_land), and the goal ends as
cancelled once the vehicle is down. On every way out the node stops commanding the engine.
"""

import json
import math
import sys
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from rocket_common.executor import make_executor

from rocket_common.geo import LocalFrame
from rocket_control.attitude_control import quaternion_from_rotation, state_from_messages
from rocket_guidance.mission import MissionConfig, MissionGuidance, check_envelope
from rocket_interfaces.action import FlyMission
from rocket_interfaces.msg import ActuatorState, GuidanceCommand, MissionStatus


# the envelope's most demanding missions used ~4.8 t in the 6-DOF tests
MIN_PROPELLANT_KG = 5000.0


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission_guidance", parameter_overrides=[Parameter("use_sim_time", value=True)])
        p = self.declare_parameter
        self.state_topic = p("state_topic", "/ground_truth/odom").value
        self.msl_origin_m = float(p("msl_origin_m", 3.0).value)
        # surface wind from the pad's anemometer (set before sending a goal; read per goal)
        p("wind_east_mps", 0.0)
        p("wind_north_mps", 0.0)
        site_path = Path(get_package_share_directory("rocket_bringup")) / "config" / "site.yaml"
        self.local_frame = LocalFrame.from_site(yaml.safe_load(site_path.read_text())["site"])

        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.odom = None
        self.actuators = None
        self.guidance = None          # MissionGuidance of the goal in flight
        self.goal_handle = None
        self.finished = None          # rclpy Future the execute callback waits on
        self.logged = 0
        self.create_subscription(Odometry, self.state_topic, lambda m: setattr(self, "odom", m), best_effort)
        self.create_subscription(ActuatorState, "/actuator_state", lambda m: setattr(self, "actuators", m),
                                 best_effort)
        self.cmd_pub = self.create_publisher(GuidanceCommand, "/guidance/command", 10)
        self.status_pub = self.create_publisher(MissionStatus, "/mission/status", 10)
        group = ReentrantCallbackGroup()
        self.action_server = ActionServer(self, FlyMission, "fly_mission", execute_callback=self._execute,
                                          goal_callback=self._goal, cancel_callback=self._cancel,
                                          callback_group=group)
        self.create_timer(0.02, self._tick, callback_group=group)
        self.get_logger().info(f"FlyMission action server ready (state topic {self.state_topic})")

    # ------------------------------------------------------------------ goal handling
    def _config(self, goal):
        e, n, u = self.local_frame.geodetic_to_enu(goal.target_latitude_deg, goal.target_longitude_deg,
                                                   goal.target_altitude_m)
        wind = np.array([self.get_parameter("wind_east_mps").value, self.get_parameter("wind_north_mps").value], float)
        return MissionConfig(target_xy=np.array([e, n], float), target_altitude_m=float(u),
                             tolerance_m=float(goal.tolerance_m), msl_origin_m=self.msl_origin_m, wind_xy=wind)

    def _goal(self, goal):
        if self.guidance is not None:
            self.get_logger().warn("FlyMission goal rejected: another mission is flying")
            return GoalResponse.REJECT
        cfg = self._config(goal)
        ok, why = check_envelope(cfg)
        a = self.actuators
        if ok and a is not None:
            # a mission needs three ignitions (ascent, boostback, landing burn) and a full
            # enough load; the vehicle does not refuel or reset between flights in one session
            ign = int(a.engine_ignitions_left[0])
            prop = float(a.lox_kg + a.rp1_kg)
            if ign < 3:
                ok, why = False, f"the centre engine has {ign} ignitions left; a mission needs 3 (restart the simulation)"
            elif prop < MIN_PROPELLANT_KG:
                ok, why = False, (f"{prop:.0f} kg of propellant left; a mission needs at least "
                                  f"{MIN_PROPELLANT_KG:.0f} kg (restart the simulation)")
        if not ok:
            self.get_logger().warn(f"FlyMission goal rejected: {why}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel(self, goal_handle):
        # accepted; the vehicle still has to come down, so the goal ends once it has landed
        self.get_logger().info("FlyMission cancel requested: abandoning the target, returning to the pad")
        return CancelResponse.ACCEPT

    async def _execute(self, goal_handle):
        goal = goal_handle.request
        cfg = self._config(goal)
        self.get_logger().info(
            f"FlyMission: target lat {goal.target_latitude_deg:.7f} lon {goal.target_longitude_deg:.7f} "
            f"alt {goal.target_altitude_m:.1f} m -> map ({cfg.target_xy[0]:.1f}, {cfg.target_xy[1]:.1f}, "
            f"{cfg.target_altitude_m:.1f}) m, tolerance {cfg.tolerance_m:.1f} m")
        self.finished = Future()
        self.goal_handle = goal_handle
        self.logged = 0
        self.guidance = MissionGuidance(cfg)
        try:
            outcome = await self.finished                  # set by _tick (or by an error below)
        finally:
            self._stop_engines()
            guidance, self.guidance, self.goal_handle = self.guidance, None, None
        result = self._result(guidance, outcome)
        if outcome == "cancelled":
            goal_handle.canceled()
        elif outcome == "succeeded":
            goal_handle.succeed()
        else:
            goal_handle.abort()
        self.get_logger().info(f"FlyMission {outcome}: {result.message}")
        return result

    def _result(self, guidance, outcome):
        r = guidance.result if guidance is not None else {}
        res = FlyMission.Result()
        res.success = bool(r.get("success", False)) and outcome == "succeeded"
        res.target_reached = bool(r.get("target_reached", False))
        res.target_miss_m = float(r.get("target_miss_m", guidance.target_miss_m if guidance else math.nan))
        res.landing_error_m = float(r.get("landing_error_m", math.nan))
        res.touchdown_speed_mps = float(r.get("touchdown_speed_mps", math.nan))
        res.touchdown_tilt_deg = float(r.get("touchdown_tilt_deg", math.nan))
        res.propellant_left_kg = float(r.get("propellant_left_kg", math.nan))
        res.final_phase = int(guidance.phase) if guidance is not None else 0
        res.message = json.dumps(r, default=float) if r else outcome
        return res

    # ------------------------------------------------------------------ flight loop
    def _tick(self):
        g, gh = self.guidance, self.goal_handle
        if g is None or gh is None or self.finished is None or self.finished.done():
            return
        if self.odom is None or self.actuators is None:
            return
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        try:
            state = state_from_messages(self.odom, self.actuators)
            if gh.is_cancel_requested and not g.aborting:
                g.abort_to_land(t, state, "goal cancelled")
            sp = g.step(t, state)
        except Exception as exc:                            # never leave the engine commanded
            self.get_logger().error(f"mission guidance failed: {exc!r}; engines off")
            g.result = {"success": False, "message": f"guidance error: {exc!r}"}
            self.finished.set_result("aborted")
            return
        for when, text in g.events[self.logged:]:
            self.get_logger().info(f"[{when:7.2f} s] {text}")
        self.logged = len(g.events)

        msg = GuidanceCommand()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = "map"
        msg.mode = sp.mode
        msg.engine_mask = sp.engine_mask
        f = sp.specific_force if sp.specific_force is not None else np.zeros(3)
        msg.specific_force.x, msg.specific_force.y, msg.specific_force.z = (float(x) for x in f)
        q = quaternion_from_rotation(sp.attitude)
        msg.attitude.x, msg.attitude.y, msg.attitude.z, msg.attitude.w = (float(x) for x in q)
        msg.max_tilt_rad = float(sp.max_tilt_rad)
        msg.legs_deploy = bool(sp.legs_deploy)
        self.cmd_pub.publish(msg)

        status = MissionStatus()
        status.header.stamp = now.to_msg()
        status.phase = int(g.phase)
        status.phase_time_s = float(t - g.phase_t0)
        status.propellant_kg = float(state.lox_kg + state.rp1_kg)
        status.target_miss_m = float(g.target_miss_m) if math.isfinite(g.target_miss_m) else math.nan
        status.detail = g.events[-1][1] if g.events else ""
        self.status_pub.publish(status)

        fb = FlyMission.Feedback()
        fb.status = status
        fb.distance_to_target_m = float(g.target_error(state))
        fb.distance_to_pad_m = float(np.linalg.norm(state.position[:2]))
        gh.publish_feedback(fb)

        if g.done:
            if g.aborting:
                outcome = "cancelled" if gh.is_cancel_requested else "aborted"
            else:
                outcome = "succeeded" if g.result.get("success") else "aborted"
            self.finished.set_result(outcome)

    def _stop_engines(self):
        msg = GuidanceCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.mode = GuidanceCommand.MODE_COAST
        msg.engine_mask = 0
        msg.attitude.w = 1.0
        msg.legs_deploy = True
        self.cmd_pub.publish(msg)


def main(argv=None):
    rclpy.init(args=argv)
    node = MissionNode()
    executor = make_executor()             # _execute awaits a Future set by _tick: nothing blocks
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
