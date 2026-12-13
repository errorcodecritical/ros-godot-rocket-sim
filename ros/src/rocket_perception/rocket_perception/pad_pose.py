"""Vehicle pose from the landing pad's ArUco markers (ROS-free).

The pad (maps/landing_pad/pad_layout.json, `pixi run make-pad`) carries DICT_4X4_50
markers of three tiers (12 m, 3.5 m, 1 m) at known map-frame positions, lying flat,
marker x east / y north at yaw 0. A down-looking camera's detections give 2D-3D corner
pairs for every visible marker; one solvePnP over all of them gives the camera pose in
map, and the URDF camera frame turns that into base_link's.

Checked on Godot frames (recordings 20261210-004201, -021357-m4-test-2): with 3+ markers
within ~100 m the base_link position is good to centimetres (0.5 m worst, while
descending fast: a frame can lag the physics state) and the attitude to ~0.1 deg; one or
two small markers far away give ambiguous fits, hence min_markers 3 and max_range_m.
"""

import json
import math
import os
from dataclasses import dataclass
from pathlib import Path

# OpenCV's parallel loops run on GNU OpenMP, whose idle workers busy-wait (spin) after every
# parallel region before sleeping. ArUco detection opens several regions per frame, so with
# one worker per hardware thread the spinning, not the detection, used most of the CPU
# (~400% on a 6-core/12-thread laptop). Idle workers sleep instead; read when cv2 loads
# libgomp, so it must be set before the import.
os.environ.setdefault("OMP_WAIT_POLICY", "PASSIVE")

import cv2  # noqa: E402
import numpy as np


@dataclass
class PadFix:
    position: np.ndarray        # base_link in map [m]
    rotation: np.ndarray        # base_link -> map
    markers: int                # markers used
    reprojection_px: float      # RMS corner reprojection error
    range_m: float              # camera distance to the marker centroid

    def sigma_m(self, focal_px):
        """1-sigma position error: pixel error scaled by range over focal length, with a floor."""
        return max(0.03, 1.5 * max(self.reprojection_px, 0.5) * self.range_m / focal_px / math.sqrt(max(self.markers, 1)))


class PadPoseEstimator:
    def __init__(self, layout_path, K, D, cam_in_base, min_markers=3, max_reproj_px=3.0, max_range_m=120.0):
        """K, D: camera intrinsics; cam_in_base: (position, rotation) of the optical frame in base_link."""
        layout = json.loads(Path(layout_path).read_text())
        self.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, layout["dictionary"]))
        self.detector = cv2.aruco.ArucoDetector(self.dictionary, cv2.aruco.DetectorParameters())
        self.corners = {}
        self.tier = {}
        self.size = {}
        for m in layout["markers"]:
            self.tier[int(m["id"])] = m.get("tier", "")
            self.size[int(m["id"])] = float(m["size_m"])
            c = np.asarray(m["center_enu"], float)
            h, yaw = 0.5 * float(m["size_m"]), math.radians(float(m.get("yaw_deg", 0.0)))
            cy, sy = math.cos(yaw), math.sin(yaw)
            local = [(-h, h), (h, h), (h, -h), (-h, -h)]          # OpenCV corner order, marker x right, y up
            self.corners[int(m["id"])] = np.array([c + [cy * x - sy * y, sy * x + cy * y, 0.0] for x, y in local])
        self.K = np.asarray(K, float).reshape(3, 3)
        self.D = np.asarray(D, float).ravel()
        self.p_bc, self.R_bc = (np.asarray(x, float) for x in cam_in_base)
        self.min_markers, self.max_reproj, self.max_range = min_markers, max_reproj_px, max_range_m

    def detect(self, image, rejected=None):
        """[(id, 4x2 corners)] of pad markers; `rejected` (a list) collects other detections
        (ids not on the pad) and candidates the decoder turned down."""
        gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
        corners, ids, cands = self.detector.detectMarkers(gray)
        found = []
        for i, c in zip(ids.ravel() if ids is not None else [], corners):
            if int(i) in self.corners:
                found.append((int(i), c.reshape(4, 2)))
            elif rejected is not None:
                rejected.append((int(i), c.reshape(4, 2)))
        if rejected is not None:
            rejected.extend((None, c.reshape(4, 2)) for c in cands)
        return found

    TIER_COLORS = {"touchdown": (60, 220, 60), "mid": (60, 160, 255), "high": (255, 150, 40)}   # RGB

    def annotate(self, image, found, fix, rejected=()):
        """RGB debug image: pad markers outlined in their tier colour with id and tier, other
        candidates in red, the whole pad layout reprojected from the fix in yellow, and a
        status line (markers, reprojection error, range, fix accepted or why not)."""
        img = cv2.cvtColor(image, cv2.COLOR_GRAY2RGB) if image.ndim == 2 else image.copy()
        for i, c in rejected:                                   # skip the decoder's tiny inner cells
            if i is not None or cv2.contourArea(c.astype(np.float32)) > 400.0:
                cv2.polylines(img, [c.astype(np.int32)], True, (230, 40, 40), 1)
        if fix is not None:
            R_cm = (fix.rotation @ self.R_bc).T
            p_c = fix.position + fix.rotation @ self.p_bc
            rvec, _ = cv2.Rodrigues(R_cm)
            tvec = -R_cm @ p_c
            for i, obj in self.corners.items():
                if (R_cm @ (obj.mean(0) - p_c))[2] <= 0.5:
                    continue
                proj, _ = cv2.projectPoints(obj, rvec, tvec, self.K, self.D)
                cv2.polylines(img, [proj.reshape(-1, 2).astype(np.int32)], True, (255, 230, 0), 1, cv2.LINE_AA)
        for i, c in found:
            col = self.TIER_COLORS.get(self.tier.get(i, ""), (255, 255, 255))
            pts = c.astype(np.int32)
            cv2.polylines(img, [pts], True, col, 2, cv2.LINE_AA)
            cv2.circle(img, tuple(pts[0]), 3, col, -1)                  # first corner: orientation
            ctr = tuple(c.mean(0).astype(int))
            label = f"{i}{self.tier.get(i, ' ')[0].upper()}"
            cv2.putText(img, label, ctr, cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(img, label, ctr, cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)
        if fix is not None:
            status = (f"fix: {fix.markers} markers, {fix.reprojection_px:.2f} px, range {fix.range_m:.0f} m, "
                      f"base ({fix.position[0]:.2f}, {fix.position[1]:.2f}, {fix.position[2]:.2f})")
        else:
            status = f"no fix: {len(found)} pad markers (need {self.min_markers}, range <= {self.max_range:.0f} m)"
        cv2.rectangle(img, (0, 0), (img.shape[1], 18), (0, 0, 0), -1)
        legend = "T touchdown  M mid  H high  yellow: layout from fix  red: rejected"
        cv2.rectangle(img, (0, img.shape[0] - 16), (img.shape[1], img.shape[0]), (0, 0, 0), -1)
        cv2.putText(img, legend, (4, img.shape[0] - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (220, 220, 220), 1, cv2.LINE_AA)
        cv2.putText(img, status, (4, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1, cv2.LINE_AA)
        return img

    def estimate(self, image):
        """PadFix, or None when too few markers are seen or the fit is poor."""
        return self.estimate_from_corners(self.detect(image))

    def estimate_from_corners(self, found):
        """PadFix from [(marker id, 4x2 image corners)]."""
        if len(found) < self.min_markers:
            return None
        obj = np.concatenate([self.corners[i] for i, _ in found])
        img = np.concatenate([c for _, c in found]).astype(np.float64)
        flag = cv2.SOLVEPNP_IPPE if len(found) == 1 else cv2.SOLVEPNP_ITERATIVE
        ok, rvec, tvec = cv2.solvePnP(obj, img, self.K, self.D, flags=flag)
        if not ok:
            return None
        if len(found) > 1:
            rvec, tvec = cv2.solvePnPRefineLM(obj, img, self.K, self.D, rvec, tvec)
        proj, _ = cv2.projectPoints(obj, rvec, tvec, self.K, self.D)
        err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
        if err > self.max_reproj:
            return None
        R_cm, _ = cv2.Rodrigues(rvec)                 # map -> camera
        R_mc = R_cm.T
        p_c = -R_mc @ tvec.ravel()
        R_mb = R_mc @ self.R_bc.T
        p_b = p_c - R_mb @ self.p_bc
        if R_mb[2, 2] < 0.5:                          # a pose upside down is a mirror solution
            return None
        rng = float(np.linalg.norm(obj.mean(axis=0) - p_c))
        if rng > self.max_range:                      # few small markers far away: ambiguous fits
            return None
        return PadFix(p_b, R_mb, len(found), err, rng)
