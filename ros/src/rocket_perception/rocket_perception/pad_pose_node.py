#!/usr/bin/env python3
"""Landing-pad pose from the down-looking ArUco cameras (rocket_perception.pad_pose).

Subscribes /camera/aruco_a|b/image_raw (+ camera_info) and publishes, per accepted
frame, base_link's pose in map as geometry_msgs/PoseWithCovarianceStamped on /pad/pose
(stamped with the image), the covariance from the fit. rocket_estimation's estimator
fuses it.

Debug (rocket_bringup/config/landing_debug.rviz): /camera/aruco_a|b/debug (annotated image,
only while someone subscribes) and /pad/markers (the pad layout in map, markers seen in the
last frames highlighted).
"""

import sys
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rocket_common.executor import spin
from sensor_msgs.msg import CameraInfo, Image
from visualization_msgs.msg import Marker, MarkerArray

from rocket_estimation.estimator_node import quat_from_R
from rocket_estimation.frames import UrdfFrames
from rocket_perception.pad_pose import PadPoseEstimator  # sets OMP_WAIT_POLICY before cv2 loads

import cv2  # noqa: E402,I100  (after pad_pose, see there)


def find_layout():
    here = Path(__file__).resolve()
    for base in here.parents:
        cand = base / "maps" / "landing_pad" / "pad_layout.json"
        if cand.exists():
            return cand
    return Path(get_package_share_directory("rocket_perception")) / "pad_layout.json"


class PadPoseNode(Node):
    def __init__(self):
        super().__init__("pad_pose", parameter_overrides=[Parameter("use_sim_time", value=True)])
        layout = self.declare_parameter("layout", str(find_layout())).value
        # one OpenCV thread: a 512x512 frame takes ~2 ms single-threaded (1.2 ms on two), so
        # 20 frames/s is ~4% of one core; more threads mostly add OpenMP overhead
        cv2.setNumThreads(int(self.declare_parameter("cv_threads", 1).value))
        # CPU budget (detection + PnP ~2 ms per 512x512 frame, annotation a few ms more):
        # frames are processed at rate_hz per camera, only while the estimate says the
        # vehicle is low enough to read the pad, and debug images at debug_rate_hz
        self.rate_hz = float(self.declare_parameter("rate_hz", 10.0).value)
        self.debug_rate_hz = float(self.declare_parameter("debug_rate_hz", 5.0).value)
        self.max_height = float(self.declare_parameter("max_height_m", 150.0).value)
        self.height = None
        self.last = {}
        self.last_debug = {}
        urdf = Path(get_package_share_directory("rocket_description")) / "urdf" / "rocket_lander.urdf"
        self.frames, self.layout = UrdfFrames(urdf), layout
        self.est = {}
        be = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        for cam in ("aruco_a", "aruco_b"):
            self.create_subscription(CameraInfo, f"/camera/{cam}/camera_info", lambda m, c=cam: self.on_info(m, c), be)
            self.create_subscription(Image, f"/camera/{cam}/image_raw", lambda m, c=cam: self.on_image(m, c), be)
        self.create_subscription(Odometry, "/odometry/filtered", self.on_odom, 10)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, "/pad/pose", 10)
        self.debug_pub = {c: self.create_publisher(Image, f"/camera/{c}/debug", 2) for c in ("aruco_a", "aruco_b")}
        self.marker_pub = self.create_publisher(MarkerArray, "/pad/markers", 2)
        self.seen = {}                      # marker id -> sim time last seen
        self.create_timer(0.2, self.publish_markers)
        self.count = 0
        self.create_timer(5.0, lambda: self.get_logger().info(f"{self.count} pad fixes published"))
        self.get_logger().info(f"pad layout {layout}")

    def on_info(self, m, cam):
        if cam not in self.est:
            self.est[cam] = PadPoseEstimator(self.layout, m.k, m.d, self.frames.in_base(m.header.frame_id))
            self.focal = m.k[0]

    def on_odom(self, m):
        self.height = m.pose.pose.position.z

    def on_image(self, m, cam):
        est = self.est.get(cam)
        if est is None or m.encoding not in ("rgb8", "bgr8", "mono8"):
            return
        now = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if now - self.last.get(cam, -1e9) < 1.0 / self.rate_hz - 1e-3:
            return
        if self.height is not None and self.height > self.max_height:
            return
        self.last[cam] = now
        ch = 1 if m.encoding == "mono8" else 3
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step // ch, ch)[:, :m.width]
        gray_or_rgb = img[:, :, 0] if ch == 1 else (img[:, :, ::-1] if m.encoding == "bgr8" else img)
        dbg = (self.debug_pub[cam].get_subscription_count() > 0
               and now - self.last_debug.get(cam, -1e9) >= 1.0 / self.debug_rate_hz - 1e-3)
        if dbg:
            self.last_debug[cam] = now
        rejected = [] if dbg else None
        found = est.detect(gray_or_rgb, rejected)
        fix = est.estimate_from_corners(found)
        for i, _ in found:
            self.seen[i] = now
        if dbg:
            out = est.annotate(gray_or_rgb, found, fix, rejected)
            d = Image()
            d.header = m.header
            d.height, d.width = out.shape[:2]
            d.encoding, d.step = "rgb8", out.shape[1] * 3
            d.data = np.ascontiguousarray(out).tobytes()
            self.debug_pub[cam].publish(d)
        if fix is None:
            return
        o = PoseWithCovarianceStamped()
        o.header.stamp = m.header.stamp
        o.header.frame_id = "map"
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = (float(x) for x in fix.position)
        q = quat_from_R(fix.rotation)
        o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
        sig = fix.sigma_m(est.K[0, 0])
        cov = np.zeros((6, 6))
        cov[0:3, 0:3] = np.eye(3) * sig ** 2
        cov[3:6, 3:6] = np.eye(3) * (2e-3 * max(fix.range_m, 1.0) / 10.0) ** 2
        o.pose.covariance = [float(x) for x in cov.ravel()]
        self.pub.publish(o)
        self.count += 1


    def publish_markers(self):
        est = next(iter(self.est.values()), None)
        if est is None or self.marker_pub.get_subscription_count() == 0:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        arr = MarkerArray()
        for i, corners in est.corners.items():
            c = corners.mean(0)
            col = est.TIER_COLORS.get(est.tier.get(i, ""), (255, 255, 255))
            live = now - self.seen.get(i, -1e9) < 0.5
            box = Marker()
            box.header.frame_id, box.ns, box.id, box.type = "map", "pad", i, Marker.CUBE
            box.pose.position.x, box.pose.position.y, box.pose.position.z = float(c[0]), float(c[1]), 0.05
            yaw = float(np.arctan2(corners[1, 1] - corners[0, 1], corners[1, 0] - corners[0, 0]))
            box.pose.orientation.z, box.pose.orientation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))
            box.scale.x = box.scale.y = est.size[i]
            box.scale.z = 0.1
            box.color.r, box.color.g, box.color.b = (x / 255.0 for x in col)
            box.color.a = 0.9 if live else 0.25
            label = Marker()
            label.header.frame_id, label.ns, label.id, label.type = "map", "pad_ids", i, Marker.TEXT_VIEW_FACING
            label.pose.position.x, label.pose.position.y, label.pose.position.z = float(c[0]), float(c[1]), 1.0 + 0.2 * est.size[i]
            label.scale.z = max(0.8, 0.25 * est.size[i])
            label.text = f"{i}"
            label.color.r = label.color.g = label.color.b = 1.0
            label.color.a = 1.0 if live else 0.4
            arr.markers += [box, label]
        self.marker_pub.publish(arr)


def main(argv=None):
    rclpy.init(args=argv)
    node = PadPoseNode()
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
