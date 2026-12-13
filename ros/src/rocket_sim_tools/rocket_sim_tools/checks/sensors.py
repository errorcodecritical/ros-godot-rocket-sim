"""Navigation-sensor check: GNSS, barometer, range sensors and ground-truth odometry
against Godot ground truth (`pixi run check sensors`).

  1. Site: Godot's GeoReference equals rocket_bringup/config/site.yaml.
  2. Ground-truth odometry: /ground_truth/odom equals the truth log (position, attitude,
     body velocities). Exercises the Godot -> ENU / ROS conversions themselves.
  3. GNSS fix: position error in ENU (bias and scatter) vs. the configured noise; rate.
     GNSS velocity vs. the antenna's true velocity.
  4. Barometer: pressure altitude (ISA) vs. true height above mean sea level.
  5. Range sensors: range vs. the true distance along the beam to the pad / ground.
A sensor's error is a FAIL beyond 3x its configured 1-sigma (6x for slowly drifting biases).
"""

import csv
import math
import re

import numpy as np
from scipy.spatial.transform import Rotation as R

from rocket_common import vehicle
from rocket_common.geo import LocalFrame

from .recording import M_GODOT_TO_ROS as M, Report

PAD_RADIUS_M = 43.0
PAD_SURFACE_M = 0.0        # ENU height of the pad surface (map origin)
TERRAIN_M = -0.1           # ground around the slab


def topic_slug(topic):
    return re.sub(r"[^A-Za-z0-9_-]+", "_", topic.strip("/")) or "root"


def _rows(path, rec=None):
    """CSV rows; with `rec`, only those stamped within the ground-truth log (the recorder
    starts on the first /clock, Godot's TruthRecorder a little later)."""
    with open(path) as f:
        rows = list(csv.DictReader(f))
    if rec is not None:
        rows = [r for r in rows if rec.sim_ns[0] <= int(r["stamp_ns"]) <= rec.sim_ns[-1]]
    return rows


def _col(rows, key, dtype=float):
    return np.array([dtype(r[key]) for r in rows])


def load_site():
    try:
        import yaml
        from ament_index_python.packages import get_package_share_directory
        from pathlib import Path
        path = Path(get_package_share_directory("rocket_bringup")) / "config" / "site.yaml"
        return yaml.safe_load(path.read_text())["site"]
    except Exception:          # noqa: BLE001  (package not built / no yaml: skip the comparison)
        return None


def run(rec):
    report = Report(f"Navigation-sensor check for {rec.name}")
    geo = rec.meta.get("geo_reference")
    if not geo:
        report.out("skipped: the recording has no GeoReference (record with the M2 scene)")
        return report
    frame = LocalFrame(geo["latitude_deg"], geo["longitude_deg"], geo["ellipsoid_height_m"])
    origin = np.array(geo["global_transform"]["origin"])

    def enu(p_godot):
        d = np.atleast_2d(p_godot) - origin
        return np.column_stack([d[:, 0], -d[:, 2], d[:, 1]])

    # 1. site
    site = load_site()
    if site is None:
        report.out("[site]     site.yaml not found (build the workspace); not compared")
    else:
        diffs = {k: abs(float(site[k]) - float(geo[k])) for k in
                 ("latitude_deg", "longitude_deg", "ellipsoid_height_m", "msl_height_m")}
        ok = diffs["latitude_deg"] < 1e-9 and diffs["longitude_deg"] < 1e-9 and \
            diffs["ellipsoid_height_m"] < 1e-6 and diffs["msl_height_m"] < 1e-6
        line = (f"[site]     GeoReference {geo['latitude_deg']:.6f}, {geo['longitude_deg']:.6f}, "
                f"h {geo['ellipsoid_height_m']} m (MSL {geo['msl_height_m']} m)")
        (report.out if ok else report.fail)(line + (" matches site.yaml" if ok else f" FAIL: differs from site.yaml {diffs}"))

    sensors = {s["properties"].get("topic_name"): s for s in rec.meta.get("sensors", [])}
    sdir = rec.path / "sensors"

    # 2. ground-truth odometry
    odo = sdir / "ground_truth_odom.csv"
    if odo.exists():
        rows = _rows(odo, rec)
        st = _col(rows, "stamp_ns", int)
        k = rec.tick_index(st)
        exact = rec.sim_ns[k] == st
        p_true = enu(rec.cols("px", "py", "pz")[k])
        p = np.column_stack([_col(rows, c) for c in "xyz"])
        q_godot = R.from_quat(rec.cols("qx", "qy", "qz", "qw")[k])
        r_ros = R.from_matrix(M @ q_godot.as_matrix() @ M.T)
        q = R.from_quat(np.column_stack([_col(rows, c) for c in ("qx", "qy", "qz", "qw")]))
        ang = np.degrees((r_ros.inv() * q).magnitude())
        v_true = r_ros.inv().apply((M @ rec.v_world[k].T).T)
        w_true = r_ros.inv().apply((M @ rec.w_world[k].T).T)
        v = np.column_stack([_col(rows, c) for c in ("vx", "vy", "vz")])
        w = np.column_stack([_col(rows, c) for c in ("wx", "wy", "wz")])
        # truth logs the COM velocity; the body origin's differs by w x r. The COM moves ~2 m
        # as propellant burns: take it per tick from the logged loads when they are there
        if all(rec.has(c) for c in ("lox_kg", "rp1_kg", "rcs_gas_kg")):
            loads = rec.cols("lox_kg", "rp1_kg", "rcs_gas_kg")[k]
            com_ros = np.array([[0.0, 0.0, vehicle.mass_properties(*row)[1]] for row in loads])
        else:
            com_ros = np.tile(M @ np.array(rec.meta["target"]["center_of_mass"] or [0, 0, 0]), (len(k), 1))
        v_true = v_true + np.cross(w_true, -com_ros)
        dp, dv, dw = (np.max(np.linalg.norm(a, axis=1)) for a in (p - p_true, v - v_true, w - w_true))
        ok = dp < 0.01 and ang.max() < 0.05 and dv < 0.01 and dw < 0.001 and exact.mean() > 0.99
        line = (f"[odometry] {len(rows)} msgs ({len(rows) / ((st[-1] - st[0]) * 1e-9):.1f} Hz): max position diff "
                f"{dp:.4f} m, attitude {ang.max():.4f} deg, velocity {dv:.4f} m/s, rate {dw:.5f} rad/s; "
                f"stamps on physics ticks {100 * exact.mean():.0f}%")
        (report.out if ok else report.fail)(line + ("" if ok else " FAIL"))
    else:
        report.out("[odometry] /ground_truth/odom not recorded")

    # 3. GNSS, 4. barometer, 5. range sensors
    for topic, s in sorted(sensors.items(), key=lambda kv: str(kv[0])):
        cls, props = s["class"], s["properties"]
        path = sdir / f"{topic_slug(topic or '')}.csv"
        if cls not in ("GnssSensorROS", "BarometerSensorROS", "RangeSensorROS"):
            continue
        label = f"{cls.replace('SensorROS', '').lower()} {topic}"
        if not path.exists():
            report.fail(f"\n[{label}] FAIL: not recorded")
            continue
        rows = _rows(path, rec)
        if not rows:
            report.fail(f"\n[{label}] FAIL: no messages within the ground-truth log")
            continue
        st = _col(rows, "stamp_ns", int)
        k = rec.tick_index(st)
        frame_col = s["column"]
        p_s = rec.cols(*(f"{frame_col}.p{c}" for c in "xyz"))[k]
        rate = len(rows) / max((st[-1] - st[0]) * 1e-9, 1e-9)
        set_rate = float(props.get("rate_hz", 0) or 0)
        report.out(f"\n[{label}] {len(rows)} msgs, {rate:.1f} Hz (set {set_rate:g})")
        if cls == "GnssSensorROS":
            _check_gnss(report, rec, frame, enu, rows, k, p_s, props, sdir, frame_col)
        elif cls == "BarometerSensorROS":
            _check_baro(report, geo, origin, rows, p_s, props)
        else:
            _check_range(report, rec, enu, rows, k, p_s, frame_col, props)
    return report


def _limit_line(report, what, err, sigma, factor=3.0):
    ok = err <= factor * sigma + 1e-9
    (report.out if ok else report.fail)(
        f"           {what}: {err:.3f} (configured 1-sigma {sigma:.3f}, limit {factor:g}x)" + ("" if ok else " FAIL"))


def _check_gnss(report, rec, frame, enu, rows, k, p_s, props, sdir, frame_col):
    llh = [frame.geodetic_to_enu(float(r["latitude_deg"]), float(r["longitude_deg"]), float(r["altitude_m"]))
           for r in rows]
    err = np.array(llh) - enu(p_s)
    mean = err.mean(axis=0)
    scatter = err.std(axis=0)
    h_white, v_white = float(props.get("horizontal_std_m", 0)), float(props.get("vertical_std_m", 0))
    bias = float(props.get("bias_std_m", 0))
    report.out(f"           error E/N/U mean {np.round(mean, 3)} m (bias), scatter {np.round(scatter, 3)} m")
    _limit_line(report, "horizontal scatter per axis [m]", float(np.max(scatter[:2])), h_white)
    _limit_line(report, "vertical scatter [m]", float(scatter[2]), v_white)
    _limit_line(report, "horizontal bias [m]", float(np.max(np.abs(mean[:2]))), bias, factor=6.0)
    _limit_line(report, "vertical bias [m]", float(abs(mean[2])), 2 * bias, factor=6.0)
    vtopic = props.get("velocity_topic_name") or ""
    vpath = sdir / f"{topic_slug(vtopic)}.csv"
    if vtopic and vpath.exists() and rec.has(f"{frame_col}.vx"):
        vrows = _rows(vpath, rec)
        kv = rec.tick_index(_col(vrows, "stamp_ns", int))
        v_true_g = rec.cols(*(f"{frame_col}.v{c}" for c in "xyz"))[kv]
        v_true = np.column_stack([v_true_g[:, 0], -v_true_g[:, 2], v_true_g[:, 1]])
        v = np.column_stack([_col(vrows, c) for c in ("vx", "vy", "vz")])
        verr = np.linalg.norm(v - v_true, axis=1)
        report.out(f"           velocity ({vtopic}): {len(vrows)} msgs")
        _limit_line(report, "velocity error RMS per axis [m/s]", float(np.sqrt(np.mean(verr ** 2) / 3)),
                    float(props.get("velocity_std_mps", 0)))


def _check_baro(report, geo, origin, rows, p_s, props):
    p = _col(rows, "pressure_pa")
    # inverse ISA troposphere
    h_meas = 288.15 / 0.0065 * (1.0 - (p / 101325.0) ** (287.053 * 0.0065 / 9.80665))
    h_true = float(geo["msl_height_m"]) + (p_s[:, 1] - origin[1])
    err = h_meas - h_true
    dpdh = 101325.0 * 9.80665 / (287.053 * 288.15)          # ~12 Pa/m at sea level
    sigma_h = float(props.get("pressure_std_pa", 0)) / dpdh
    bias_h = float(props.get("pressure_bias_std_pa", 0)) / dpdh
    report.out(f"           pressure altitude - true MSL height: mean {err.mean():+.3f} m (bias), "
               f"scatter {err.std():.3f} m; true height {h_true.mean():.2f} m MSL")
    _limit_line(report, "scatter [m]", float(err.std()), sigma_h)
    _limit_line(report, "bias [m]", float(abs(err.mean())), bias_h, factor=6.0)


def _check_range(report, rec, enu, rows, k, p_s, frame_col, props):
    r = _col(rows, "range_m")
    max_r = _col(rows, "max_range_m")
    q = R.from_quat(rec.cols(*(f"{frame_col}.q{c}" for c in "xyzw"))[k])
    beam_g = q.apply(np.array([0.0, -1.0, 0.0]))          # RayCast3D target along local -Y
    beam = np.column_stack([beam_g[:, 0], -beam_g[:, 2], beam_g[:, 1]])
    p = enu(p_s)
    ground = np.where(np.hypot(p[:, 0], p[:, 1]) <= PAD_RADIUS_M, PAD_SURFACE_M, TERRAIN_M)
    down = -beam[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        r_true = np.where(down > 1e-3, (p[:, 2] - ground) / down, np.inf)
    # only the pad slab's height is known here (the map's terrain is not flat): judge only the
    # samples whose beam meets the ground on the pad
    foot = p[:, :2] + beam[:, :2] * np.where(np.isfinite(r_true), r_true, 0.0)[:, None]
    on_pad = np.isfinite(r_true) & (r_true > 0.0) & (np.hypot(foot[:, 0], foot[:, 1]) <= PAD_RADIUS_M)
    known = on_pad | ~np.isfinite(r_true)
    if (~known).any():
        report.out(f"           {int((~known).sum())} of {len(r)} beams meet the ground off the pad "
                   "(terrain height unknown): not judged")
    hit = known & np.isfinite(r) & np.isfinite(r_true) & (r_true <= max_r)
    miss_ok = ((~np.isfinite(r)) == (~np.isfinite(r_true) | (r_true > max_r)))[known]
    if not len(miss_ok):
        miss_ok = np.ones(1, bool)
    if hit.any():
        err = r[hit] - r_true[hit]
        sigma = float(props.get("range_std_m", 0)) + float(props.get("range_std_fraction", 0)) * float(np.mean(r_true[hit]))
        report.out(f"           range - true distance to the surface: mean {err.mean():+.4f} m, "
                   f"scatter {err.std():.4f} m at {np.mean(r_true[hit]):.2f} m")
        _limit_line(report, "scatter [m]", float(err.std()), sigma)
        _limit_line(report, "bias [m]", float(abs(err.mean())), sigma)
    ok = miss_ok.mean() > 0.99
    (report.out if ok else report.fail)(
        f"           hit / no-hit agrees with truth for {100 * miss_ok.mean():.1f}% of messages" + ("" if ok else " FAIL"))
