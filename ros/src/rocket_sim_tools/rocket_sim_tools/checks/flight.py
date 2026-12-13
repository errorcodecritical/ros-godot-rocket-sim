"""Flight check: what a hop or FlyMission flight did, from Godot ground truth.

    pixi run check mission [recordings/<run>]

Reads /mission/status (recorded as sensors/mission_status.csv) for the phase timeline and
the target (the guidance's first status line names it), and judges the flight on
ground truth alone: closest approach to the target, apex, touchdown (vertical and
lateral speed, tilt, distance from the pad centre), whether the vehicle stays upright,
propellant and RCS gas left, engine ignitions, peak dynamic pressure and angle of attack.

Pass criteria follow the flight software's own acceptance (rocket_guidance.mission
MissionConfig / test_hop_closed_loop.py): a mission must meet the target within its
tolerance and land |vz| < 3 m/s, lateral < 2.5 m/s, tilt < 8 deg, within 20 m of the pad
centre; a hop must land |vz| < 3 m/s, lateral < 1 m/s, tilt < 3 deg, within 10 m.
"""

import csv
import math
import re

import numpy as np
from scipy.spatial.transform import Rotation as R

from rocket_common import vehicle

from .recording import Report

PHASES = ("IDLE", "ASCENT", "COAST", "FLIP", "BOOSTBACK", "DESCENT", "LANDING_BURN", "LANDED", "ABORT")
FOOT_RADIUS_M = 4.5            # foot pads from the axis (the lowest foot of a tilted vehicle)
IMPACT_ACCEL = 80.0            # [m/s^2] more than the engine can give: ground contact
MISSION = dict(vz=3.0, lateral=2.5, tilt=8.0, offset=20.0)
HOP = dict(vz=3.0, lateral=1.0, tilt=3.0, offset=10.0)

_TARGET = re.compile(r"target [\(\[]\s*([-\d.e+]+),\s*([-\d.e+]+)(?:,\s*([-\d.e+]+))?\s*[\)\]] m"
                     r"(?:.*?apex ([-\d.e+]+) m)?(?:.*?tolerance ([-\d.e+]+) m)?")


def _status(rec):
    path = rec.path / "sensors" / "mission_status.csv"
    if not path.exists():
        return []
    with open(path) as f:
        return [r for r in csv.DictReader(f) if rec.sim_ns[0] <= int(r["stamp_ns"]) <= rec.sim_ns[-1]]


def _target(status):
    """(target ENU or None, tolerance) from the guidance's status details."""
    for r in status:
        m = _TARGET.search(r.get("detail", ""))
        if m:
            x, y = float(m.group(1)), float(m.group(2))
            z = m.group(3) or m.group(4)
            if z is None:
                continue
            return np.array([x, y, float(z)]), float(m.group(5) or 25.0)
    return None, 25.0


def run(rec, plt=None):
    report = Report(f"Flight check for {rec.name}")
    geo = rec.meta.get("geo_reference")
    if not geo:
        report.out("skipped: the recording has no GeoReference (record with the M2 scene)")
        return report
    origin = np.array(geo["global_transform"]["origin"])
    d = rec.cols("px", "py", "pz") - origin
    p = np.column_stack([d[:, 0], -d[:, 2], d[:, 1]])                     # base_link, map ENU
    v = np.column_stack([rec.v_world[:, 0], -rec.v_world[:, 2], rec.v_world[:, 1]])
    up = R.from_quat(rec.cols("qx", "qy", "qz", "qw")).apply([0.0, 1.0, 0.0])  # body axis, Godot
    tilt = np.degrees(np.arccos(np.clip(up[:, 1], -1.0, 1.0)))
    t = rec.sim
    h = p[:, 2] + vehicle.FEET_BOTTOM_Z                                    # feet above the pad plane
    lowest = h - FOOT_RADIUS_M * np.sin(np.radians(np.minimum(tilt, 90.0)))

    status = _status(rec)
    target, tol = _target(status)
    kind = "mission" if target is not None else "hop"
    crit = MISSION if kind == "mission" else HOP

    # phase timeline
    if status:
        report.out(f"[phases]   {kind}, {len(status)} status messages")
        last = None
        t0 = rec.sim_ns[0]
        for r in status:
            ph = int(r["phase"])
            if ph != last:
                report.out(f"           {(int(r['stamp_ns']) - t0) * 1e-9:7.2f} s  {PHASES[ph] if ph < len(PHASES) else ph:12s} "
                           f"{r.get('detail', '')[:110]}")
                last = ph
    else:
        report.out("[phases]   /mission/status not recorded; judged as a hop")

    # lift-off, apex, touchdown
    air = np.where(h > 2.0)[0]
    if not len(air):
        report.fail("[flight]   FAIL: the vehicle never left the pad")
        return report
    i_lift = air[0]
    a = np.r_[0.0, np.linalg.norm(np.diff(rec.v_world, axis=0), axis=1) / rec.tick]
    after = np.arange(len(t)) > i_lift
    contact = after & ((lowest <= 0.05) | ((a > IMPACT_ACCEL) & (np.r_[0.0, v[:-1, 2]] < -0.3)))
    i_apex = int(np.argmax(p[:, 2]))
    report.out(f"[flight]   lift-off at {t[i_lift]:.2f} s; apex {p[i_apex, 2]:.1f} m (base_link) at {t[i_apex]:.2f} s, "
               f"{np.hypot(*p[i_apex, :2]):.1f} m from the pad")
    q_dyn = rec.cols("dynamic_pressure_pa")[:, 0] if rec.has("dynamic_pressure_pa") else None
    aoa = rec.cols("aoa_deg")[:, 0] if rec.has("aoa_deg") else None
    flying = after & ~np.cumsum(contact).astype(bool)
    if q_dyn is not None and flying.any():
        j = np.argmax(np.where(flying, q_dyn, -1))
        report.out(f"           peak dynamic pressure {q_dyn[j]:.0f} Pa at {t[j]:.1f} s"
                   + (f" (angle of attack there {aoa[j]:.0f} deg)" if aoa is not None else ""))
    if rec.has("thrust_center_n"):
        lit = rec.cols("thrust_center_n")[:, 0] > 1000.0
        report.out(f"           engine ignitions {int(np.sum(lit[1:] & ~lit[:-1]) + lit[0])}")

    if target is not None:
        miss = np.linalg.norm(p - target, axis=1)
        j = int(np.argmin(np.where(np.arange(len(t)) >= i_lift, miss, np.inf)))
        line = (f"[target]   ({target[0]:.1f}, {target[1]:.1f}, {target[2]:.1f}) m, tolerance {tol:.0f} m: closest "
                f"approach {miss[j]:.1f} m at {t[j]:.2f} s (h {p[j, 2]:.0f} m, speed {np.linalg.norm(v[j]):.1f} m/s)")
        (report.out if miss[j] <= tol else report.fail)(line + ("" if miss[j] <= tol else " FAIL"))

    if not contact.any():
        report.fail("[landing]  FAIL: no touchdown in the recording")
        return report
    k = int(np.argmax(contact))
    kb = max(k - 1, 0)                                                      # just before contact
    vz, vl, off = v[kb, 2], float(np.hypot(*v[kb, :2])), float(np.hypot(*p[k, :2]))
    report.out(f"[landing]  touchdown at {t[k]:.2f} s: vertical {vz:+.2f} m/s, lateral {vl:.2f} m/s, "
               f"tilt {tilt[kb]:.1f} deg, {off:.1f} m from the pad centre"
               + ("" if off <= 43.0 else " (off the pad)"))
    for name, val, lim in (("vertical speed [m/s]", abs(vz), crit["vz"]), ("lateral speed [m/s]", vl, crit["lateral"]),
                           ("tilt [deg]", tilt[kb], crit["tilt"]), ("distance from the pad centre [m]", off, crit["offset"])):
        ok = val < lim
        (report.out if ok else report.fail)(f"           {name}: {val:.2f} (limit {lim:g})" + ("" if ok else " FAIL"))
    settle = (t >= t[k] + 2.0)
    if settle.any():
        tmax = float(np.max(tilt[settle]))
        ok = tmax < 10.0
        (report.out if ok else report.fail)(f"           standing 2 s later: max tilt {tmax:.1f} deg" + ("" if ok else " FAIL (toppled)"))
    if rec.has("lox_kg"):
        lox, rp1, gas = (rec.cols(c)[k, 0] for c in ("lox_kg", "rp1_kg", "rcs_gas_kg"))
        report.out(f"           propellant left {lox + rp1:.0f} kg, RCS gas left {gas:.1f} kg")

    if plt is not None:
        fig, ax = plt.subplots(1, 2, figsize=(12, 5))
        ax[0].plot(p[:, 0], p[:, 1], lw=1)
        ax[0].add_patch(plt.Circle((0, 0), 43.0, fill=False, ls="--", color="grey"))
        if target is not None:
            ax[0].plot(*target[:2], "r*", ms=12)
        ax[0].plot(*p[k, :2], "kx")
        ax[0].set_aspect("equal")
        ax[0].set_xlabel("east [m]")
        ax[0].set_ylabel("north [m]")
        ax[0].set_title("ground track (pad dashed)")
        ax[1].plot(t, p[:, 2], label="height [m]")
        ax[1].plot(t, tilt, label="tilt [deg]")
        if target is not None:
            ax[1].axhline(target[2], color="r", ls=":", label="target height")
        ax[1].axvline(t[k], color="k", ls="--", lw=0.8)
        ax[1].set_xlabel("sim time [s]")
        ax[1].legend()
        fig.tight_layout()
        fig.savefig(rec.output_dir() / "mission_flight.png", dpi=110)
        plt.close(fig)
    return report
