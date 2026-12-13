"""Run the ESKF over a recording (`pixi run record` folder) and compare with ground truth.

    python -m rocket_estimation.replay recordings/<run> [--urdf path] [--plot]

Feeds the recorded IMU, GNSS, barometer and range messages in stamp order exactly as the
ROS node would, and reports the estimate's position, velocity and attitude error against
/ground_truth/odom (base_link), overall and in the last 30 m above the pad.
"""

import argparse
import csv
import heapq
import math
import sys
from pathlib import Path

import numpy as np

from rocket_common.geo import LocalFrame
from rocket_estimation.eskf import Eskf, EskfConfig
from rocket_estimation.frames import UrdfFrames

SENSOR_FILES = {
    "imu": "imu/imu_a_data.csv",
    "gnss_primary": "sensors/gnss_primary_fix.csv",
    "gnss_primary_vel": "sensors/gnss_primary_vel.csv",
    "gnss_secondary": "sensors/gnss_secondary_fix.csv",
    "baro": "sensors/baro_pressure.csv",
    "radar": "sensors/radar_altimeter_range.csv",
    "range_a": "sensors/rangefinder_down_a_range.csv",
    "range_b": "sensors/rangefinder_down_b_range.csv",
}
RANGE_LINKS = {"radar": "radar_altimeter_down_link", "range_a": "rangefinder_down_a_link",
               "range_b": "rangefinder_down_b_link"}
# 1-sigma (fixed, fraction of range) per range sensor: the Godot RangeSensorROS settings with
# a margin (the filter treats successive samples as independent)
RANGE_NOISE = {"radar": (0.15, 0.008), "range_a": (0.04, 0.002), "range_b": (0.04, 0.002)}


def quat_to_R(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def default_urdf():
    here = Path(__file__).resolve()
    for base in [here.parents[i] for i in range(len(here.parents))]:
        for cand in (base / "rocket_description" / "urdf" / "rocket_lander.urdf",
                     base / "src" / "rocket_description" / "urdf" / "rocket_lander.urdf",
                     base / "ros" / "src" / "rocket_description" / "urdf" / "rocket_lander.urdf"):
            if cand.exists():
                return cand
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory("rocket_description")) / "urdf" / "rocket_lander.urdf"
    except Exception:
        raise FileNotFoundError("rocket_lander.urdf not found; pass --urdf")


class SensorSetup:
    """Lever arms and beam directions (base_link) of the sensors the filter uses."""

    def __init__(self, urdf):
        f = UrdfFrames(urdf)
        self.imu = f.in_base("imu_a_link")[0]
        self.gnss_primary = f.in_base("gnss_primary_link")[0]
        self.gnss_secondary = f.in_base("gnss_secondary_link")[0]
        self.baro = f.in_base("static_pressure_link")[0]
        self.ranges = {}
        for key, link in RANGE_LINKS.items():
            p, R = f.in_base(link)
            self.ranges[key] = (p, R @ np.array([1.0, 0.0, 0.0]))       # sensor_msgs/Range: along +x


def events(run):
    """Merged (stamp_ns, kind, row) stream of the recorded sensor messages."""
    streams = []
    for kind, rel in SENSOR_FILES.items():
        path = Path(run) / rel
        if path.exists():
            with open(path) as f:
                rows = list(csv.DictReader(f))
            streams.append([(int(r["stamp_ns"]), i, kind, r) for i, r in enumerate(rows)])
    for stamp, _, kind, row in heapq.merge(*streams, key=lambda e: (e[0], e[1])):
        yield stamp, kind, row


def run_filter(run, urdf=None, cfg=None, frame=None, use_ranges=True):
    """Returns (filter, list of (t, p, v, R, sigma_pos)) at every IMU sample."""
    setup = SensorSetup(urdf or default_urdf())
    frame = frame or LocalFrame(28.485712, -80.542963, -26.0)
    ekf = Eskf(cfg, imu_lever=setup.imu)
    out = []
    first_fix = None
    for stamp, kind, r in events(run):
        t = stamp * 1e-9
        if kind == "imu":
            if not ekf.initialized:
                if first_fix is None:
                    continue
                R0 = quat_to_R(*(float(r[k]) for k in ("qx", "qy", "qz", "qw")))
                ekf.initialize(t, R0, first_fix - R0 @ setup.gnss_primary)
                continue
            ekf.predict(t, [float(r[k]) for k in ("wx", "wy", "wz")], [float(r[k]) for k in ("ax", "ay", "az")])
            p, v, R, _ = ekf.base_state()
            out.append((t, p, v, R, ekf.sigmas()["pos"]))
        elif kind in ("gnss_primary", "gnss_secondary"):
            enu = np.array(frame.geodetic_to_enu(float(r["latitude_deg"]), float(r["longitude_deg"]), float(r["altitude_m"])))
            if kind == "gnss_primary" and first_fix is None:
                first_fix = enu
            prim = kind == "gnss_primary"
            ekf.update_gnss_position(enu, setup.gnss_primary if prim else setup.gnss_secondary, 0 if prim else 1, t=t)
        elif kind == "gnss_primary_vel":
            ekf.update_gnss_velocity([float(r[k]) for k in ("vx", "vy", "vz")], setup.gnss_primary, t=t)
        elif kind == "baro":
            ekf.update_baro(float(r["pressure_pa"]), setup.baro, t=t)
        elif use_ranges and kind in setup.ranges:
            lever, beam = setup.ranges[kind]
            ekf.update_range(float(r["range_m"]), lever, beam, float(r.get("max_range_m", "inf")), *RANGE_NOISE[kind], t=t)
    return ekf, out


def truth(run):
    with open(Path(run) / "sensors" / "ground_truth_odom.csv") as f:
        rows = list(csv.DictReader(f))
    t = np.array([int(r["stamp_ns"]) * 1e-9 for r in rows])
    p = np.array([[float(r[k]) for k in "xyz"] for r in rows])
    Rs = [quat_to_R(*(float(r[k]) for k in ("qx", "qy", "qz", "qw"))) for r in rows]
    vb = np.array([[float(r[k]) for k in ("vx", "vy", "vz")] for r in rows])
    v = np.array([R @ x for R, x in zip(Rs, vb)])
    return t, p, v, Rs


def compare(out, tr):
    """Errors of the estimate against ground truth interpolated to the estimate's stamps
    (truth is logged at another rate)."""
    tt, tp, tv, tR = tr
    te = np.array([o[0] for o in out])
    ok = (te >= tt[0]) & (te <= tt[-1])
    te = te[ok]
    outs = [o for o, k in zip(out, ok) if k]
    pt = np.column_stack([np.interp(te, tt, tp[:, i]) for i in range(3)])
    vt = np.column_stack([np.interp(te, tt, tv[:, i]) for i in range(3)])
    near = np.clip(np.searchsorted(tt, te), 1, len(tt) - 1)
    near = np.where(np.abs(tt[near - 1] - te) < np.abs(tt[near] - te), near - 1, near)
    e_p = np.array([o[1] for o in outs]) - pt
    e_v = np.array([o[2] for o in outs]) - vt
    e_a = np.degrees([np.arccos(np.clip((np.trace(tR[i].T @ o[3]) - 1) / 2, -1, 1)) for o, i in zip(outs, near)])
    h = pt[:, 2] - 13.49
    sig = np.array([o[4] for o in outs])
    return e_p, e_v, e_a, h, sig, te


def report(e_p, e_v, e_a, h, sig):
    def line(name, m):
        if not m.any():
            return f"{name}: no samples"
        hp = np.linalg.norm(e_p[m][:, :2], axis=1)
        return (f"{name}: horizontal position RMS {np.sqrt(np.mean(hp ** 2)):.2f} m (max {hp.max():.2f}), vertical RMS "
                f"{np.sqrt(np.mean(e_p[m][:, 2] ** 2)):.2f} m (max {np.abs(e_p[m][:, 2]).max():.2f}), velocity RMS "
                f"{np.sqrt(np.mean(np.sum(e_v[m] ** 2, axis=1))):.3f} m/s, attitude RMS {np.sqrt(np.mean(e_a[m] ** 2)):.3f} deg "
                f"(max {e_a[m].max():.3f}); 3-sigma covers position {100 * np.mean(np.all(np.abs(e_p[m]) <= 3 * sig[m] + 1e-3, axis=1)):.0f}%")
    return "\n".join([line("whole run", np.ones(len(h), bool)), line("below 30 m", h < 30.0)])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("--urdf", default=None)
    ap.add_argument("--no-ranges", action="store_true", help="ignore the range sensors")
    args = ap.parse_args(argv)
    ekf, out = run_filter(args.run, args.urdf, use_ranges=not args.no_ranges)
    e_p, e_v, e_a, h, sig, _ = compare(out, truth(args.run))
    print(report(e_p, e_v, e_a, h, sig))
    print("updates accepted/offered:", {k: f"{a}/{n}" for k, (a, n) in ekf.stats.items()})
    print(f"final biases: accel {np.round(ekf.b_a, 4)}, gyro {np.round(ekf.b_g, 6)}, baro {ekf.b_h:.2f} m")
    return 0


if __name__ == "__main__":
    sys.exit(main())
