#!/usr/bin/env python3
"""Mission control for the Godot test campaign (rocket/monte_carlo.gd).

The campaign runs in Godot: it puts the vehicle back on the pad, applies the run's
dispersions (wind, thrust, aerodynamics, loads, ...), and judges the flight from Godot's
ground truth. This node is the operator in the loop: for every new MissionRequest it

  1. waits for the state estimate to be back (the estimator re-initialises on the request),
  2. gives the mission node the surface wind the request reports (anemometer),
  3. sends the FlyMission goal - geodetic, as mission control would,
  4. cancels the goal after cancel_after_s, when the request asks for it.

Nothing here simulates or judges anything.
"""

import sys
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rocket_common.executor import spin

from rocket_common.geo import LocalFrame
from rocket_interfaces.action import FlyMission
from rocket_interfaces.msg import MissionRequest


class CampaignOperator(Node):
    def __init__(self):
        super().__init__("campaign_operator", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.state_topic = self.declare_parameter("state_topic", "/odometry/filtered").value
        self.settle_s = float(self.declare_parameter("settle_s", 3.0).value)
        self.mission_node = self.declare_parameter("mission_node", "mission_guidance").value
        site_path = Path(get_package_share_directory("rocket_bringup")) / "config" / "site.yaml"
        self.frame = LocalFrame.from_site(yaml.safe_load(site_path.read_text())["site"])
        self.client = ActionClient(self, FlyMission, "fly_mission")
        self.params = AsyncParameterClient(self, self.mission_node)
        self.create_subscription(MissionRequest, "/mission/request", self.on_request, 10)
        self.create_subscription(Odometry, self.state_topic, self.on_odom,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.request = None          # the request being served
        self.t_request = None        # sim time it arrived
        self.odom_t = None           # sim time of the latest state estimate
        self.goal = None             # ClientGoalHandle once accepted
        self.t_goal = None
        self.sent = False
        self.cancelled = False
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f"waiting for MissionRequests from Godot (state: {self.state_topic})")

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, m):
        self.odom_t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_request(self, m):
        if self.request is not None and m.request_id == self.request.request_id:
            return
        if m.kind != MissionRequest.KIND_MISSION:              # hops: the hop node serves those
            self.request = m
            self.sent = True
            return
        if self.goal is not None:
            self.get_logger().warn(f"new request while run {self.request.run} is still flying: cancelling it")
            self.goal.cancel_goal_async()
        self.request, self.t_request = m, self.now_s()
        self.goal, self.t_goal, self.sent, self.cancelled = None, None, False, False
        self.get_logger().info(
            f"run {m.run}: target ({m.target_east_m:.0f}, {m.target_north_m:.0f}, {m.target_up_m:.0f}) m, "
            f"wind ({m.wind_east_mps:.1f}, {m.wind_north_mps:.1f}) m/s"
            + (f", cancel after {m.cancel_after_s:.1f} s" if m.cancel_after_s >= 0 else ""))

    def tick(self):
        r, now = self.request, self.now_s()
        if r is None:
            return
        if not self.sent:
            fresh = self.odom_t is not None and self.odom_t > self.t_request + 0.5 and now - self.odom_t < 0.5
            if now - self.t_request < self.settle_s or not fresh:
                return
            if not self.client.server_is_ready():
                self.get_logger().warn("FlyMission server not available yet", throttle_duration_sec=5.0)
                return
            self.sent = True
            if self.params.services_are_ready():
                self.params.set_parameters([Parameter("wind_east_mps", value=float(r.wind_east_mps)),
                                            Parameter("wind_north_mps", value=float(r.wind_north_mps))])
            lat, lon, alt = self.frame.enu_to_geodetic(r.target_east_m, r.target_north_m, r.target_up_m)
            goal = FlyMission.Goal(target_latitude_deg=float(lat), target_longitude_deg=float(lon),
                                   target_altitude_m=float(alt), tolerance_m=float(r.tolerance_m))
            run = r.run
            fut = self.client.send_goal_async(goal)
            fut.add_done_callback(lambda f, run=run: self.on_goal(f, run))
            return
        if (self.goal is not None and not self.cancelled and r.cancel_after_s >= 0.0 and self.t_goal is not None
                and now - self.t_goal >= r.cancel_after_s):
            self.cancelled = True
            self.get_logger().info(f"run {r.run}: cancelling the goal ({r.cancel_after_s:.1f} s after sending it)")
            self.goal.cancel_goal_async()

    def on_goal(self, fut, run):
        handle = fut.result()
        if self.request is None or self.request.run != run:
            return
        if not handle.accepted:
            self.get_logger().error(f"run {run}: FlyMission goal rejected (see the mission node's log)")
            return
        self.goal, self.t_goal = handle, self.now_s()
        handle.get_result_async().add_done_callback(lambda f, run=run: self.on_result(f, run))

    def on_result(self, fut, run):
        res = fut.result().result
        self.get_logger().info(f"run {run}: FlyMission ended: success {res.success}, target miss "
                               f"{res.target_miss_m:.1f} m, landing error {res.landing_error_m:.1f} m")
        if self.request is not None and self.request.run == run:
            self.goal = None


def main(argv=None):
    rclpy.init(args=argv)
    node = CampaignOperator()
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
