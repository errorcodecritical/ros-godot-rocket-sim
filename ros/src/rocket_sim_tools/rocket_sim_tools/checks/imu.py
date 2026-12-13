"""IMU check: recorded sensor_msgs/Imu against Godot ground truth.

Per IMU:
  1. Delivery: messages received vs. samples produced, gaps between received samples,
     ROS stamp vs. the physics tick the sample was taken at.
  2. Replica: re-runs the IMUSensorROS algorithm (src/imu_sensor) on ground truth.
     A difference beyond the injected noise means transport or conversion is broken
     (this is the pass/fail criterion).
  3. Gyro vs. the physics engine's angular velocity, averaged over each sample interval.
  4. Accelerometer vs. the true specific force (sensor-point velocity change minus
     gravity), per interval and over 0.5 s; reading at rest vs. physics gravity;
     error vs. distance from the world origin (float32 position effects would grow with it).
Plus rigid-body consistency between IMUs when there are several.

Supports recordings of IMU algorithm v3 (from 2026-12-08: src/common/frames.h axes,
per-tick velocity integration, noise properties). Older recordings are rejected.
"""

import numpy as np
from scipy.spatial.transform import Rotation as R

from .recording import M_GODOT_TO_ROS as M, Report, rms, stats

DISTANCE_BANDS = [(0, 150), (150, 300), (300, 600), (600, np.inf)]
REPLICA_TOL_FLOOR = 5e-3        # CSV rounding (~1e-3) with margin
NOISE_TOL_FACTOR = 5.0          # replica tolerance: this many times the injected 3-axis noise


def imu_ids(rec):
    return sorted(f.stem[len("imu_"):-len("_data")] for f in (rec.path / "imu").glob("imu_*_data.csv"))


def _match_ticks(rec, stamps, q_meas, Rs):
    """Index of the tick whose orientation each message carries (-1 if none; ambiguous flagged)."""
    qe = R.from_matrix(M @ Rs.as_matrix() @ M.T).as_quat()
    idx = np.full(len(stamps), -1)
    ambiguous = np.ones(len(stamps), bool)
    for k, st in enumerate(stamps):
        lo = np.searchsorted(rec.sim_ns, st - 400_000_000)
        hi = np.searchsorted(rec.sim_ns, st + 50_000_000)
        if hi <= lo:
            continue
        err = 1 - np.abs(qe[lo:hi] @ q_meas[k])
        idx[k] = lo + int(np.argmin(err))
        ambiguous[k] = np.sum(err < err.min() + 1e-9) > 1
    return idx, ambiguous


def check_imu(rec, imu, report, plt=None):
    out = report.out
    sensor = next((s for s in rec.sensors("IMUSensorROS") if s["properties"].get("ipc_id") == f"imu_{imu}"), None)
    csv_path = rec.path / "imu" / f"imu_{imu}_data.csv"
    if sensor is None or not csv_path.exists():
        report.fail(f"\n=== IMU {imu} ===\nFAIL: no data recorded")
        return None
    props = sensor["properties"]
    frame = props["frame_id"]
    if "angular_velocity_noise_std" not in props:
        report.fail(f"\n=== IMU {imu} ({frame}) ===\nFAIL: recorded with a pre-v3 IMU (before 2026-12-08); "
                    f"re-record with the current extension")
        return None
    v_s = rec.sensor_velocity(frame)
    if v_s is None:
        report.fail(f"\n=== IMU {imu} ({frame}) ===\nFAIL: ground truth lacks {frame}.vx/vy/vz; "
                    f"re-record with the current TruthRecorder")
        return None

    rate = float(props["update_rate_hz"])
    noise = {k: float(props.get(f"{k}_noise_std", 0.0) or 0.0)
             for k in ("orientation", "angular_velocity", "linear_acceleration")}
    if props.get("use_project_gravity", False):
        g_imu = np.array(rec.meta["default_gravity_vector"], float) * rec.gravity
    else:
        g_imu = np.array(props["gravity"], float)
    tick = rec.tick
    n_tick = int(round(1 / (rate * tick)))
    sdt = n_tick * tick

    d = np.genfromtxt(csv_path, delimiter=",", names=True, dtype=None, encoding=None)
    st = d["stamp_ns"].astype(np.int64)
    q_meas = np.column_stack([d[c] for c in ("qx", "qy", "qz", "qw")])
    w_meas = np.column_stack([d[c] for c in ("wx", "wy", "wz")])
    a_meas = np.column_stack([d[c] for c in ("ax", "ay", "az")])
    p, Rs = rec.sensor_pose(frame)

    out(f"\n=== IMU {imu} ({frame}, {rate:g} Hz, gravity {np.linalg.norm(g_imu):.5f}) ===")
    if any(noise.values()):
        out(f"[noise]    injected white noise std: orientation {noise['orientation']} rad, "
            f"angular velocity {noise['angular_velocity']} rad/s, acceleration {noise['linear_acceleration']} m/s2 "
            f"(included in every error below)")

    # 1. delivery & timing
    idx, ambiguous = _match_ticks(rec, st, q_meas, Rs)
    ok = (idx >= n_tick) & ~ambiguous
    in_span = rec.in_span(st)
    expected = (rec.sim_ns[-1] - rec.sim_ns[0]) * 1e-9 * rate
    oki = np.where(ok)[0]
    gaps = idx[oki[1:]] - idx[oki[:-1]]
    gaps = gaps[np.diff(oki) == 1]
    lat = (st[ok] - rec.sim_ns[idx[ok]]) * 1e-6
    out(f"[delivery] received {in_span.sum()} of ~{expected:.0f} produced samples "
        f"({100 * in_span.sum() / expected:.0f}%); gaps between consecutive received samples "
        f"(physics ticks): {dict(zip(*map(list, np.unique(gaps, return_counts=True))))}")
    out(f"[timing]   ROS stamp - true sample time: median {np.median(lat):.1f} ms, "
        f"5-95% [{np.percentile(lat, 5):.1f}, {np.percentile(lat, 95):.1f}] ms")

    j = idx[ok]
    wm, am = w_meas[ok], a_meas[ok]

    # 2. replica of the C++ algorithm: rotation vector over the interval / its length, and the
    # per-tick integral of R_k^T (dv_k - g dt) divided by the interval length.
    w_rep = ((Rs[j - n_tick].inv() * Rs[j]).as_rotvec() / sdt) @ M.T
    dv = np.vstack([np.zeros((1, 3)), np.diff(v_s, axis=0)]) - g_imu * tick
    f_tick = Rs.inv().apply(dv) / tick
    a_rep = np.array([f_tick[jj - n_tick + 1:jj + 1].mean(0) for jj in j]) @ M.T
    tol_w = max(REPLICA_TOL_FLOOR, NOISE_TOL_FACTOR * np.sqrt(3) * noise["angular_velocity"])
    tol_a = max(REPLICA_TOL_FLOOR, NOISE_TOL_FACTOR * np.sqrt(3) * noise["linear_acceleration"])
    e_w, e_a = rms(wm - w_rep), rms(am - a_rep)
    line = (f"[replica]  C++ algorithm re-run on truth: gyro RMS diff {e_w:.1e} rad/s (limit {tol_w:.0e}), "
            f"accel RMS diff {e_a:.1e} m/s2 (limit {tol_a:.0e})")
    if e_w <= tol_w and e_a <= tol_a:
        out(line + " OK")
    else:
        report.fail(line + " FAIL: transport or conversion differs from the algorithm")

    # 3. gyro vs truth. The engine integrates orientation with the post-step rate, so the
    # rotation from tick j-n to j is driven by the rates logged at ticks j-n+1..j.
    w_true = np.array([Rs[jj - n_tick + 1:jj + 1].inv().apply(rec.w_world[jj - n_tick + 1:jj + 1]).mean(0)
                       for jj in j]) @ M.T
    air = rec.free[j]
    out(f"[gyro]     vs engine rate, all samples: {stats(wm - w_true)} rad/s")
    out(f"           airborne (>0.5 s from impacts): {stats((wm - w_true)[air])} rad/s")

    # 4. accelerometer vs truth
    acc = np.full_like(p, np.nan)
    acc[1:] = np.diff(v_s, axis=0) / tick
    f_true = Rs.inv().apply(acc - rec.g_world) @ M.T
    f_int = np.array([np.nanmean(f_true[jj - n_tick + 1:jj + 1], axis=0) for jj in j])
    out(f"[accel]    vs true interval-mean specific force, all: {stats(am - f_int)} m/s2")
    out(f"           airborne (>0.5 s from impacts): {stats((am - f_int)[air])} m/s2")

    win = int(0.5 / tick)
    f_smooth = np.column_stack([np.convolve(np.nan_to_num(f_true[:, i]), np.ones(win) / win, mode="same")
                                for i in range(3)])
    t_meas = (st - rec.sim_ns[0]) * 1e-9
    n_avg = max(1, int(round(0.5 * rate)))          # 0.5 s of samples, same span as the truth window
    a_smooth = np.column_stack([np.convolve(a_meas[:, i], np.ones(n_avg) / n_avg, mode="same") for i in range(3)])
    k_meas = rec.tick_index(st)
    airborne = rec.free[k_meas] & in_span
    airborne[:n_avg] = airborne[-n_avg:] = False
    diff = a_smooth[airborne] - f_smooth[k_meas][airborne]
    out(f"           0.5 s averages while airborne: RMS {rms(diff):.3f} m/s2, "
        f"mean {np.round(np.nanmean(diff, 0), 3)}")
    rest = in_span & (rec.speed[k_meas] < 0.01) & (np.linalg.norm(rec.w_world[k_meas], axis=1) < 1e-4)
    if rest.sum() > 5:
        f_rest = np.linalg.norm(a_meas[rest], axis=1).mean()
        out(f"           at rest ({rest.sum()} msgs): |f| {f_rest:.5f} vs physics gravity {rec.gravity:.5f} "
            f"-> bias {f_rest - rec.gravity:+.5f}")
    dist = np.linalg.norm(p[j], axis=1)
    for lo_d, hi_d in DISTANCE_BANDS:
        s_d = air & (dist >= lo_d) & (dist < hi_d)
        if s_d.sum() >= 50:
            out(f"           at {lo_d:.0f}-{hi_d:.0f} m from origin ({s_d.sum()} airborne samples): "
                f"{stats((am - f_int)[s_d])} m/s2")

    if plt is not None:
        _figures(rec, imu, plt, j, wm, w_true, t_meas, a_meas, in_span, f_true, f_smooth, st, lat, rate)
    return {"j": j, "w": wm}


def rigid_body(results, report):
    """Gyros on one rigid body must agree sample for sample."""
    names = list(results)
    common = results[names[0]]["j"]
    for n in names[1:]:
        common = np.intersect1d(common, results[n]["j"])
    if not len(common):
        return

    def at(n):
        pos = {v: i for i, v in enumerate(results[n]["j"])}
        return results[n]["w"][[pos[c] for c in common]]

    diff = max(np.abs(at(names[0]) - at(n)).max() for n in names[1:])
    report.out(f"\n[rigid body] max gyro difference between IMUs on {len(common)} common samples: "
               f"{diff:.2e} rad/s (includes injected noise; ~0 without)")


def run(rec, imus=None, plt=None):
    report = Report(f"IMU check for {rec.name}: {rec.sim[-1]:.1f} s of ground truth at "
                    f"{rec.meta['physics_ticks_per_second']} Hz, physics gravity {rec.gravity}")
    results = {}
    for imu in imus or imu_ids(rec):
        r = check_imu(rec, imu, report, plt)
        if r is not None:
            results[imu] = r
    if len(results) > 1:
        rigid_body(results, report)
    return report


def _figures(rec, imu, plt, j, wm, w_true, t_meas, a_meas, in_span, f_true, f_smooth, st, lat, rate):
    out_dir = rec.output_dir()
    fig, axes = plt.subplots(3, 1, figsize=(13, 9), sharex=True)
    for i, ax in enumerate(axes):
        ax.plot(rec.sim[j], w_true[:, i], lw=2, color="0.75", label="true (interval mean)")
        ax.plot(rec.sim[j], wm[:, i], ".", ms=2.5, label="IMU")
        ax.set_ylabel(f"ω_{'xyz'[i]} [rad/s]")
        ax.grid(alpha=0.3)
    axes[0].set_title(f"IMU {imu} gyro vs truth")
    axes[0].legend(loc="upper left")
    axes[-1].set_xlabel("sim time [s]")
    fig.tight_layout()
    fig.savefig(out_dir / f"imu_{imu}_gyro.png", dpi=110)
    plt.close(fig)

    fig, axes = plt.subplots(3, 1, figsize=(13, 9), sharex=True)
    for i, ax in enumerate(axes):
        ax.plot(rec.sim, f_true[:, i], lw=0.5, color="0.8", label="true per tick")
        ax.plot(rec.sim, f_smooth[:, i], lw=2, color="k", label="true 0.5 s mean")
        ax.plot(t_meas[in_span], a_meas[in_span, i], ".", ms=2, label="IMU")
        ax.set_ylabel(f"f_{'xyz'[i]} [m/s²]")
        ax.set_ylim(-40, 40)
        ax.grid(alpha=0.3)
    axes[0].set_title(f"IMU {imu} specific force vs truth (sensor axes)")
    axes[0].legend(loc="upper left")
    axes[-1].set_xlabel("sim time [s]")
    fig.tight_layout()
    fig.savefig(out_dir / f"imu_{imu}_accel.png", dpi=110)
    plt.close(fig)

    fig, axes = plt.subplots(1, 2, figsize=(13, 4))
    axes[0].hist(np.diff(st[in_span]) * 1e-6, bins=np.arange(0, 60, 1))
    axes[0].axvline(1000 / rate, color="r", ls="--", label=f"{rate:g} Hz")
    axes[0].set_xlabel("interval between received stamps [ms]")
    axes[0].legend()
    axes[1].hist(lat, bins=40)
    axes[1].set_xlabel("ROS stamp − true sample time [ms]")
    for ax in axes:
        ax.grid(alpha=0.3)
    fig.suptitle(f"IMU {imu} delivery timing")
    fig.tight_layout()
    fig.savefig(out_dir / f"imu_{imu}_timing.png", dpi=110)
    plt.close(fig)
