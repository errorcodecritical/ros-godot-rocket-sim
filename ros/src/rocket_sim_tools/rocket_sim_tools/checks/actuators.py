"""Actuator check: ActuatorCommand -> Godot actuator models -> /joint_states, /actuator_state.

Needs a recording with /actuator_command, /joint_states and /actuator_state (e.g.
`pixi run actuator-test` while `pixi run record` runs).
  1. Joints vs URDF: positions within limits, rates within the URDF velocity limits.
  2. Joint tracking: a rate-limited replica of every commanded joint, driven by the
     recorded commands, must match /joint_states; the best-fitting command latency is
     reported (a wrong axis, sign, limit or rate fails here).
  3. Pose mapping: the joint nodes' rotations in Godot's ground truth, read as a
     rotation about the URDF axis (frames.h), must equal /joint_states.
  4. Engines: no thrust while OFF, ignition count bookkeeping, and the measured
     ignition delay, time to minimum throttle and shutdown tail-off.
  5. RCS: achieved valve duty vs command (PWM quantisation and minimum impulse bit).
  6. Command timeout: engaged after the commands stop.
"""

import csv
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as R

from .recording import M_GODOT_TO_ROS as M, Report

ENGINE_OFF, ENGINE_STARTING, ENGINE_RUNNING, ENGINE_SHUTDOWN = range(4)
JOINT_TOL_RAD = 0.01
POSE_TOL_RAD = 0.01
RCS_TOL = 0.03
RCS_PWM_PERIOD_S = 0.1      # rocket_actuators.gd defaults
RCS_MIN_PULSE_S = 0.02


def _vehicle():
    from rocket_common import vehicle
    return vehicle


def load_urdf_joints(path=None):
    """{joint: (axis, lower, upper, velocity)} of the revolute joints."""
    if path is None:
        from ament_index_python.packages import get_package_share_directory
        path = Path(get_package_share_directory("rocket_description")) / "urdf" / "rocket_lander.urdf"
    joints = {}
    for j in ET.parse(path).getroot().iter("joint"):
        if j.get("type") != "revolute":
            continue
        axis = np.array([float(x) for x in j.find("axis").get("xyz").split()])
        lim = j.find("limit")
        joints[j.get("name")] = (axis / np.linalg.norm(axis), float(lim.get("lower")),
                                 float(lim.get("upper")), float(lim.get("velocity")))
    return joints


def _read_csv(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    if not rows:
        return {}
    return {k: np.array([float(r[k]) if r[k] != "" else np.nan for r in rows]) for k in rows[0]}


def _joint_series(path):
    """{joint: (stamp_ns array, position, velocity)} from the long-format joint_states.csv."""
    series = {}
    with open(path) as f:
        for r in csv.DictReader(f):
            s = series.setdefault(r["name"], ([], [], []))
            s[0].append(int(r["stamp_ns"]))
            s[1].append(float(r["position"]))
            s[2].append(float(r["velocity"] or 0.0))
    return {k: (np.array(a, np.int64), np.array(b), np.array(c)) for k, (a, b, c) in series.items()}


def _replica(t_ns, cmd_t_ns, cmd_v, q0, lower, upper, rate, delay_s, dt, hold_after_ns, bandwidth_hz=0.0):
    """Joint following the command (delayed by delay_s) through the servo model of
    rocket_actuators.gd: first-order lag (bandwidth_hz, 0 = none), then the rate limit.
    Holds its position after hold_after_ns (command timeout)."""
    grid = np.arange(t_ns[0], t_ns[-1] + 1, int(dt * 1e9), dtype=np.int64)
    idx = np.searchsorted(cmd_t_ns, grid - int(delay_s * 1e9), side="right") - 1
    q = np.empty(len(grid))
    cur = ref = q0
    step = rate * dt
    alpha = 1.0 - np.exp(-2 * np.pi * bandwidth_hz * dt) if bandwidth_hz > 0 else 1.0
    for k, i in enumerate(idx):
        if grid[k] - int(delay_s * 1e9) <= hold_after_ns and i >= 0:
            target = min(max(cmd_v[i], lower), upper)
            ref += (target - ref) * alpha
            cur += min(max(ref - cur, -step), step)
        else:
            ref = cur
        q[k] = cur
    return np.interp(t_ns, grid, q)


def _bandwidths(rec):
    """Servo bandwidth per commanded joint from RocketActuators' recorded settings (0 if absent)."""
    comp = next((c for c in (rec.meta.get("components") or {}).values()
                 if c.get("class") == "RocketActuators"), None)
    props = comp["properties"] if comp else {}
    g, f = float(props.get("gimbal_bandwidth_hz", 0.0)), float(props.get("fin_bandwidth_hz", 0.0))
    return {j: (g if "gimbal" in j else f) for j in
            ["engine_center_gimbal_x_joint", "engine_center_gimbal_y_joint"]
            + [f"grid_fin_{x}_joint" for x in ("px", "py", "nx", "ny")]}


def run(rec, plt=None):
    vehicle = _vehicle()
    report = Report(f"Actuator check for {rec.name}")
    cmd_path = rec.path / "actuator" / "actuator_command.csv"
    state_path = rec.path / "actuator" / "actuator_state.csv"
    js_path = rec.path / "joint_states.csv"
    if not (cmd_path.exists() and state_path.exists() and js_path.exists()):
        report.out("skipped: the recording has no /actuator_command, /actuator_state or /joint_states "
                   "(record while `pixi run actuator-test` runs)")
        return report
    cmd = _read_csv(cmd_path)
    st = _read_csv(state_path)
    js = _joint_series(js_path)
    urdf = load_urdf_joints()
    dt = rec.tick
    cmd_t = cmd["stamp_ns"].astype(np.int64)
    last_cmd = int(cmd_t[-1])
    report.out(f"{len(cmd_t)} commands over {(cmd_t[-1] - cmd_t[0]) * 1e-9:.1f} s, "
               f"{len(st['stamp_ns'])} actuator states, joints: {len(js)}")

    # 1. limits and rates
    report.out("\n[joints]   URDF limits and rate limits")
    for name, (axis, lower, upper, vel) in urdf.items():
        if name not in js:
            report.fail(f"           {name}: FAIL not in /joint_states")
            continue
        _, q, v = js[name]
        out_of = np.sum((q < lower - 1e-6) | (q > upper + 1e-6))
        vmax = float(np.max(np.abs(v)))
        line = f"           {name}: range [{q.min():+.4f}, {q.max():+.4f}] rad, max |rate| {vmax:.3f} (limit {vel:g}) rad/s"
        if out_of or vmax > vel * 1.001 + 1e-6:
            report.fail(line + " FAIL")
        else:
            report.out(line)

    # 2. tracking replica, best common latency
    commanded = {"engine_center_gimbal_x_joint": "gimbal_x", "engine_center_gimbal_y_joint": "gimbal_y",
                 **{f"grid_fin_{f}_joint": f"grid_fin.{f}" for f in vehicle.GRID_FINS}}
    commanded = {j: c for j, c in commanded.items() if j in js and j in urdf and c in cmd}
    # The bridge holds the last command; Godot holds the surfaces once the command times out.
    timeout_ns = _first_timeout_after(st, last_cmd)
    hold_after = timeout_ns if timeout_ns is not None else np.iinfo(np.int64).max
    bw = _bandwidths(rec)
    best = None
    for delay in np.arange(0.0, 0.3 + 1e-9, dt):
        errs = []
        for j, c in commanded.items():
            t, q, _ = js[j]
            _, lower, upper, vel = urdf[j]
            model = _replica(t, cmd_t, cmd[c], q[0], lower, upper, vel, delay, dt, hold_after, bw[j])
            errs.append(np.max(np.abs(model - q)))
        score = max(errs) if errs else 0.0
        if best is None or score < best[1]:
            best = (delay, score, errs)
    delay, worst, errs = best
    if any(bw.values()):
        report.out(f"\n[servos]   modelled bandwidth: gimbal {bw['engine_center_gimbal_x_joint']:g} Hz, "
                   f"grid fins {bw['grid_fin_px_joint']:g} Hz")
    line = (f"\n[tracking] servo replica of {len(commanded)} commanded joints: best command latency "
            f"{delay * 1e3:.1f} ms (sim time), max error {worst:.4f} rad (limit {JOINT_TOL_RAD})")
    (report.out if worst <= JOINT_TOL_RAD else report.fail)(line + ("" if worst <= JOINT_TOL_RAD else " FAIL"))
    for (j, _), e in zip(commanded.items(), errs):
        report.out(f"           {j}: max error {e:.4f} rad")

    # 3. Godot pose vs joint_states through the URDF axis
    report.out("\n[pose]     Godot joint node rotation about the URDF axis vs /joint_states")
    for j, (axis, *_rest) in urdf.items():
        link = j[:-len("_joint")] + "_link"
        cols = [f"{link}.local_q{c}" for c in "xyzw"]
        if not all(rec.has(c) for c in cols) or j not in js:
            report.out(f"           {j}: no ground truth for {link}")
            continue
        t, q, _ = js[j]
        quat = R.from_quat(rec.cols(*cols))
        q_truth_ref = np.interp(rec.sim_ns[0], t, q)
        a_local = M.T @ axis
        q_godot = q_truth_ref + (quat[0].inv() * quat).as_rotvec() @ a_local
        k = (rec.sim_ns >= t[0]) & (rec.sim_ns <= t[-1])
        diff = np.abs(q_godot[k] - np.interp(rec.sim_ns[k], t, q))
        # one physics tick of motion may separate the truth row from the published state
        tol = POSE_TOL_RAD + urdf[j][3] * dt
        line = f"           {j}: max |Godot - joint_states| {diff.max() if len(diff) else 0:.4f} rad"
        (report.out if (not len(diff) or diff.max() <= tol) else report.fail)(
            line + ("" if (not len(diff) or diff.max() <= tol) else " FAIL"))

    # 4. engines
    report.out("\n[engines]")
    st_t = st["stamp_ns"].astype(np.int64)
    for e in vehicle.ENGINES:
        state = st[f"engine_state.{e}"].astype(int)
        thrust = st[f"engine_thrust_n.{e}"]
        thr = st[f"engine_throttle.{e}"]
        ign = st[f"engine_ignitions_left.{e}"].astype(int)
        c = cmd[f"engine_throttle.{e}"]
        off_thrust = (state == ENGINE_OFF) & (thrust > 1.0)
        bad_off = int(np.sum(off_thrust[1:] & off_thrust[:-1]))
        starts = np.where((state[1:] == ENGINE_STARTING) & (state[:-1] != ENGINE_STARTING))[0] + 1
        used = int(ign[0] - ign[-1]) if len(ign) else 0
        line = f"           {e}: {len(starts)} ignitions (ignitions left {ign[0]} -> {ign[-1]})"
        problems = []
        if bad_off:
            problems.append(f"thrust while OFF in {bad_off} samples")
        if np.any(np.diff(ign) > 0):
            problems.append("ignition count increased")
        if used != len(starts):
            problems.append(f"ignition count dropped by {used}")
        for s in starts:
            t_cmd = _last_rise(cmd_t, c, st_t[s])
            combustion = _first(st_t, (thr > 0.0) & (st_t >= st_t[s]))
            first_thrust = _first(st_t, (thrust > 1.0) & (st_t >= st_t[s]))
            at_min = _first(st_t, (state == ENGINE_RUNNING) & (st_t >= st_t[s]))
            fall = _first(cmd_t, (c <= 0.001) & (cmd_t > st_t[s]))
            zero = _first(st_t, (thr <= 0.0) & (st_t > (fall if fall is not None else st_t[-1])))
            parts = []
            if t_cmd is not None:
                parts.append(f"command -> ignition {(st_t[s] - t_cmd) * 1e-6:.0f} ms")
                if combustion is not None:
                    parts.append(f"-> combustion {(combustion - t_cmd) * 1e-6:.0f} ms")
                if first_thrust is not None:
                    parts.append(f"-> positive net thrust {(first_thrust - t_cmd) * 1e-6:.0f} ms "
                                 "(later at sea level: ambient pressure on the nozzle exit)")
            if combustion is not None and at_min is not None:
                parts.append(f"spool-up to min throttle {(at_min - combustion) * 1e-6:.0f} ms")
            if fall is not None and zero is not None:
                parts.append(f"shutdown command -> zero throttle {(zero - fall) * 1e-6:.0f} ms")
            peak = float(np.max(thr[(st_t >= st_t[s]) & (st_t <= (zero or st_t[-1]))], initial=0.0))
            parts.append(f"peak throttle {peak:.2f}")
            line += f"\n             ignition at {(st_t[s] - rec.sim_ns[0]) * 1e-9:.2f} s: " + "; ".join(parts)
        (report.fail if problems else report.out)(line + (f"  FAIL: {'; '.join(problems)}" if problems else ""))

    # 5. RCS duty
    report.out("\n[rcs]      achieved valve duty vs command (constant-duty spans >= 0.5 s)")
    period_ticks = max(1, round(RCS_PWM_PERIOD_S / dt))
    min_ticks = int(np.ceil(RCS_MIN_PULSE_S / dt - 1e-9))
    for r in vehicle.RCS:
        duty = cmd[f"rcs.{r}"]
        valve = st[f"rcs_duty.{r}"]
        for value, t0, t1 in _spans(cmd_t, duty, min_len_ns=500_000_000):
            if value <= 0.0:
                continue
            sel = (st_t >= t0 + 100_000_000) & (st_t < t1)
            if sel.sum() < 10:
                continue
            measured = float(np.mean(valve[sel]))
            on_ticks = round(value * period_ticks)
            expected = 0.0 if on_ticks < min_ticks else on_ticks / period_ticks   # default PWM settings
            line = f"           {r}: duty {value:.2f} -> open {measured:.2f} (expected ~{expected:.2f})"
            ok = abs(measured - expected) <= RCS_TOL
            (report.out if ok else report.fail)(line + ("" if ok else " FAIL"))

    # 6. timeout
    after = st_t > last_cmd
    span_after = (st_t[-1] - last_cmd) * 1e-9 if after.any() else 0.0
    if timeout_ns is not None:
        report.out(f"\n[timeout]  engaged {(timeout_ns - last_cmd) * 1e-6:.0f} ms (sim time) after the last command")
    elif span_after >= 3.0:
        report.fail(f"\n[timeout]  FAIL: not engaged within {span_after:.1f} s after the last command")
    else:
        report.out(f"\n[timeout]  not observed (recording ends {span_after:.1f} s after the last command)")

    if plt is not None:
        _figure(rec, plt, js, commanded, cmd_t, cmd, urdf, delay, dt, hold_after, bw)
    return report


def _first(t, mask):
    i = np.flatnonzero(mask)
    return int(t[i[0]]) if len(i) else None


def _last_rise(t, values, before_ns):
    """Stamp of the last 0 -> >0 command transition at or before before_ns."""
    on = values > 0.001
    rises = np.flatnonzero(on[1:] & ~on[:-1]) + 1
    if on[0]:
        rises = np.r_[0, rises]
    rises = rises[t[rises] <= before_ns]
    return int(t[rises[-1]]) if len(rises) else None


def _first_timeout_after(st, last_cmd_ns):
    t = st["stamp_ns"].astype(np.int64)
    return _first(t, (st["command_timed_out"] > 0.5) & (t > last_cmd_ns))


def _spans(t, v, min_len_ns):
    """(value, start, end) of runs of constant command value."""
    out = []
    start = 0
    for i in range(1, len(v) + 1):
        if i == len(v) or v[i] != v[start]:
            if t[i - 1] - t[start] >= min_len_ns:
                out.append((float(v[start]), int(t[start]), int(t[i - 1])))
            start = i
    return out


def _figure(rec, plt, js, commanded, cmd_t, cmd, urdf, delay, dt, hold_after, bw):
    if not commanded:
        return
    fig, axes = plt.subplots(len(commanded), 1, figsize=(12, 2.2 * len(commanded)), sharex=True, squeeze=False)
    t0 = rec.sim_ns[0]
    for ax, (j, c) in zip(axes[:, 0], commanded.items()):
        t, q, _ = js[j]
        _, lower, upper, vel = urdf[j]
        model = _replica(t, cmd_t, cmd[c], q[0], lower, upper, vel, delay, dt, hold_after, bw[j])
        ax.step((cmd_t - t0) * 1e-9, np.clip(cmd[c], lower, upper), where="post", color="0.7", label="command")
        ax.plot((t - t0) * 1e-9, model, color="k", lw=2, label="servo replica")
        ax.plot((t - t0) * 1e-9, q, ".", ms=2, label="/joint_states")
        ax.set_ylabel(j.replace("_joint", ""), fontsize=8)
        ax.grid(alpha=0.3)
    axes[0, 0].legend(loc="upper right", fontsize=8)
    axes[-1, 0].set_xlabel("sim time [s]")
    fig.tight_layout()
    fig.savefig(rec.output_dir() / "actuators_joints.png", dpi=100)
    plt.close(fig)
