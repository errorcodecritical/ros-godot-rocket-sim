"""Camera check: recorded images and CameraInfo against the URDF/TF tree and Godot ground truth.

Per camera:
  1. frame_id: connected to base_link in /tf_static.
  2. Mounting: Godot camera pose (godot_meta.json) vs. the pose of its frame_id in the
     URDF/TF tree: position, view direction (Godot -Z vs frame z), image right (+X vs x)
     and image down (-Y vs y), i.e. frame_id must be the camera's optical frame.
  3. CameraInfo: present, same frame_id and size, intrinsics equal to an ideal pinhole
     derived from the Godot camera's fov / keep_aspect and the image size.
  4. Timing: frame rate, stamps on the physics tick grid (= sim time of a rendered
     physics state), monotonic, interval spread.
  5. Repeated frames while the rocket moves (only featureless views may repeat).
Plus the run's render frame rate and real-time factor.
"""

import csv
import json
import math

import numpy as np
from scipy.spatial.transform import Rotation as R

from .recording import M_GODOT_TO_ROS as M, Report

KEEP_WIDTH = 0                  # Godot Camera3D.KEEP_WIDTH
POSITION_TOL_M = 0.01
ANGLE_TOL_DEG = 0.5
K_TOL = 1e-3
FEATURELESS_LUMA_STD = 1.0


def angle_deg(a, b):
    return math.degrees(math.acos(float(np.clip(np.dot(a, b) / np.linalg.norm(a) / np.linalg.norm(b), -1, 1))))


def expected_k(fov_deg, keep_aspect, width, height):
    half = math.tan(math.radians(fov_deg) / 2)
    f = (width / 2) / half if keep_aspect == KEEP_WIDTH else (height / 2) / half
    return np.array([f, 0, (width - 1) / 2, 0, f, (height - 1) / 2, 0, 0, 1], float)


def _check_mounting(rec, cam, fid, report):
    pose = rec.pose_in_base(fid)
    if pose is None:
        report.fail(f"[frame]    FAIL: '{fid}' is not connected to base_link in /tf_static")
        return
    t_f, q_f = pose
    Rf = q_f.as_matrix()
    rel = cam["relative_to_target"]
    p_g = M @ np.array(rel["origin"])
    Rg = R.from_quat(rel["quat_xyzw"]).as_matrix()
    view, right, down = M @ Rg @ [0, 0, -1.0], M @ Rg @ [1.0, 0, 0], M @ Rg @ [0, -1.0, 0]
    a_view, a_right, a_down = angle_deg(view, Rf[:, 2]), angle_deg(right, Rf[:, 0]), angle_deg(down, Rf[:, 1])
    dp = np.linalg.norm(p_g - t_f)
    line = (f"position diff {dp:.3f} m, view vs z {a_view:.2f} deg, right vs x {a_right:.2f} deg, "
            f"down vs y {a_down:.2f} deg")
    if dp < POSITION_TOL_M and max(a_view, a_right, a_down) < ANGLE_TOL_DEG:
        report.out(f"[mounting] OK: {line}")
    else:
        report.fail(f"[mounting] FAIL: {line}"
                    + ("" if a_view < ANGLE_TOL_DEG else "  (frame_id is not this camera's optical frame?)"))


def _check_info(rec, props, fid, slug, width, height, report):
    base = slug.rsplit("_", 2)[0] if slug.endswith("image_raw") else slug
    info_path = rec.path / "camera" / f"{base}_camera_info.json"
    if not info_path.exists():
        report.fail(f"[info]     FAIL: no CameraInfo recorded ({info_path.name})")
        return
    info = json.loads(info_path.read_text())
    fov = float(props.get("fov", float("nan")))
    keep = int(props.get("keep_aspect", 1))
    k = np.array(info["k"], float)
    k_err = float(np.max(np.abs(k - expected_k(fov, keep, width, height))))
    same = info["frame_id"] == fid and info["width"] == width and info["height"] == height
    hfov = 2 * math.degrees(math.atan((width / 2) / k[0])) if k[0] else float("nan")
    vfov = 2 * math.degrees(math.atan((height / 2) / k[4])) if k[4] else float("nan")
    line = (f"{info['width']}x{info['height']} fx=fy={k[0]:.2f} cx={k[2]:.1f} cy={k[5]:.1f} "
            f"(hfov {hfov:.1f} deg, vfov {vfov:.1f} deg; Godot fov {fov:g} across "
            f"{'width' if keep == KEEP_WIDTH else 'height'}), max |K - expected| {k_err:.2e}, "
            f"frame_id {'matches' if info['frame_id'] == fid else 'DIFFERS: ' + info['frame_id']}")
    if same and k_err < K_TOL:
        report.out(f"[info]     OK: {line}")
    else:
        report.fail(f"[info]     FAIL: {line}")


def _check_timing(rec, props, rows, report):
    st = np.array([int(r["stamp_ns"]) for r in rows], np.int64)
    in_span = rec.in_span(st)
    rate = float(props.get("stream_rate_hz", 30.0))
    span = (st[-1] - st[0]) * 1e-9
    d = np.diff(st) * 1e-6
    on_grid = np.mean(np.abs(((st[in_span] - rec.sim_ns[0]) + rec.tick_ns // 2) % rec.tick_ns
                             - rec.tick_ns // 2) <= 1000)
    monotonic = bool(np.all(d > 0))
    line = (f"{len(st)} frames over {span:.1f} s = {len(st) / span:.2f} fps (set {rate:g}); "
            f"monotonic {monotonic}; on physics-tick grid {100 * on_grid:.0f}%; "
            f"interval ms median {np.median(d):.1f}, 5-95% [{np.percentile(d, 5):.1f}, {np.percentile(d, 95):.1f}]")
    if monotonic and on_grid > 0.99:
        report.out(f"[timing]   {line}")
    else:
        report.fail(f"[timing]   FAIL: {line}")
    return st, in_span


def _check_repeats(rec, rows, st, in_span, report):
    rep = np.array([int(r["repeat_of_previous"]) for r in rows], bool)
    std = np.array([float(r["luma_std"]) for r in rows])
    moving = rec.moving[rec.tick_index(st)] & in_span
    sel = rep & moving
    line = f"[repeats]  {rep.sum()} total, {sel.sum()} while moving"
    if not sel.any():
        report.out(line)
    elif np.median(std[sel]) < FEATURELESS_LUMA_STD:
        report.out(f"{line} (luma std median {np.median(std[sel]):.2f}: featureless views)")
    else:
        report.fail(f"{line} FAIL: textured frames repeated (luma std median {np.median(std[sel]):.2f} "
                    f"vs {np.median(std[moving]):.2f} for all moving frames)")


def run(rec):
    rtf, fps, per_frame = rec.render_stats()
    report = Report(f"Camera check for {rec.name}: real-time factor {rtf:.2f}, "
                    f"render ~{fps:.1f} fps, physics ticks per frame median {per_frame:.0f}")
    cameras = rec.sensors("CameraSensorROS")
    if not cameras:
        report.fail("FAIL: no CameraSensorROS in godot_meta.json")
    for cam in cameras:
        props = cam["properties"]
        fid, topic = props.get("frame_id", ""), props.get("topic_name", "")
        slug = topic.strip("/").replace("/", "_")
        report.out(f"\n=== {cam['path'].split('/')[-1]} ({topic}, frame_id '{fid}') ===")
        _check_mounting(rec, cam, fid, report)
        csv_path = rec.path / "camera" / f"{slug}.csv"
        rows = list(csv.DictReader(open(csv_path))) if csv_path.exists() else []
        if not rows:
            report.fail("[images]   FAIL: no images recorded")
            continue
        _check_info(rec, props, fid, slug, int(rows[0]["width"]), int(rows[0]["height"]), report)
        st, in_span = _check_timing(rec, props, rows, report)
        _check_repeats(rec, rows, st, in_span, report)
    return report
