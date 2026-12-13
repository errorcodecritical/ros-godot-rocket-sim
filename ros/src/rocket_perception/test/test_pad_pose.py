"""Pad pose from marker corners: project the layout from a known pose, recover it."""

import math
from pathlib import Path

import cv2
import numpy as np

from rocket_estimation.frames import UrdfFrames
from rocket_perception.pad_pose import PadPoseEstimator

REPO = Path(__file__).resolve().parents[4]
LAYOUT = REPO / "maps" / "landing_pad" / "pad_layout.json"
URDF = REPO / "ros" / "src" / "rocket_description" / "urdf" / "rocket_lander.urdf"
K = [256.0, 0.0, 255.5, 0.0, 256.0, 255.5, 0.0, 0.0, 1.0]


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def test_recovers_the_pose_from_projected_markers():
    cam = UrdfFrames(URDF).in_base("cam_aruco_down_a_optical_frame")
    est = PadPoseEstimator(LAYOUT, K, [0] * 5, cam)
    R_mb = rot_z(0.4) @ cv2.Rodrigues(np.array([0.05, -0.03, 0.0]))[0]
    p_b = np.array([3.0, -2.0, 45.0])
    R_mc, p_c = R_mb @ cam[1], p_b + R_mb @ cam[0]
    rvec, _ = cv2.Rodrigues(R_mc.T)
    tvec = -R_mc.T @ p_c
    found = []
    for i, corners in est.corners.items():
        img, _ = cv2.projectPoints(corners, rvec, tvec, np.array(K).reshape(3, 3), np.zeros(5))
        img = img.reshape(4, 2)
        if (R_mc.T @ (corners.mean(0) - p_c))[2] > 0 and np.all((img > 0) & (img < 511)):
            found.append((i, img + np.random.default_rng(i).normal(0, 0.3, img.shape)))
    fix = est.estimate_from_corners(found)
    assert fix is not None and fix.markers >= 3
    assert np.linalg.norm(fix.position - p_b) < 0.1
    assert math.degrees(math.acos(min(1.0, (np.trace(R_mb.T @ fix.rotation) - 1) / 2))) < 0.3


def test_detects_a_rendered_marker():
    est = PadPoseEstimator(LAYOUT, K, [0] * 5, (np.zeros(3), np.eye(3)), min_markers=1)
    img = np.full((300, 300), 255, np.uint8)
    img[50:250, 50:250] = cv2.aruco.generateImageMarker(est.dictionary, 3, 200)
    assert [i for i, _ in est.detect(img)] == [3]
