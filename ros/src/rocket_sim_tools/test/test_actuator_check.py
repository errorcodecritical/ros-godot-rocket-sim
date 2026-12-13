"""The actuator check against synthetic recordings from a Python model of
rocket/rocket_actuators.gd (same dynamics, same defaults).

A correct recording must pass; a flipped joint axis in Godot's ground truth, or joints
moving faster than the URDF allows, must fail.
"""

import csv
import json
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as R

from rocket_common import vehicle
from rocket_interfaces.msg import ActuatorCommand
from rocket_sim_tools import actuator_test
from rocket_sim_tools.checks import actuators
from rocket_sim_tools.checks.recording import M_GODOT_TO_ROS as M, Recording

TICK = 1 / 300
MIN_THROTTLE = 0.4
IGNITION_DELAY, SPOOL_UP, SHUTDOWN, THROTTLE_RATE = 0.35, 0.5, 0.25, 0.6
PWM_PERIOD, MIN_PULSE, TIMEOUT = 0.1, 0.02, 0.5
LATENCY_TICKS = 2


def command_series(profile, rate_hz=50.0, duration=22.0):
    """[(stamp_s, ActuatorCommand)] as actuator_test would publish them."""
    out = []
    for k in range(int(duration * rate_hz)):
        t = k / rate_hz
        cmd = ActuatorCommand()
        if not actuator_test.PROFILES[profile](t, cmd):
            break
        out.append((t, cmd))
    return out


def simulate(profile, urdf, rate_scale=1.0, flip_axis=None, duration=22.0):
    cmds = command_series(profile)
    cmd_t = np.array([c[0] for c in cmds])
    joints = list(urdf)
    q = {j: 0.0 for j in joints}
    target = dict(q)
    engines = {e: dict(state=0, t=0.0, thr=0.0, frm=0.0, ign=4) for e in vehicle.ENGINES}
    rcs_tick = 0
    open_ticks = np.zeros(len(vehicle.RCS))
    state_ticks = 0
    rest = {j: R.from_euler("y", 30 * i, degrees=True) for i, j in enumerate(joints)}
    rows_js, rows_st, rows_truth = [], [], []
    n_ticks = int(duration / TICK)
    for k in range(1, n_ticks + 1):
        t = k * TICK
        i = np.searchsorted(cmd_t, t - LATENCY_TICKS * TICK, side="right") - 1
        timed_out = i < 0 or (t - LATENCY_TICKS * TICK) - cmd_t[i] > TIMEOUT
        cmd = cmds[i][1] if i >= 0 else ActuatorCommand()
        values = dict(zip(vehicle.COMMAND_NAMES, actuators_command_values(cmd)))
        for j in joints:
            _, lo, hi, vel = urdf[j]
            key = {"engine_center_gimbal_x_joint": "gimbal_x", "engine_center_gimbal_y_joint": "gimbal_y"}.get(
                j, f"grid_fin/{j[len('grid_fin_'):-len('_joint')]}" if j.startswith("grid_fin") else None)
            if key is not None:
                target[j] = q[j] if timed_out else min(max(values[key], lo), hi)
            step = vel * rate_scale * TICK
            q[j] += min(max(target[j] - q[j], -step), step)
        for n, e in engines.items():
            c = 0.0 if timed_out else values[f"engine_throttle/{n}"]
            lit = c > 0.001
            e["t"] += TICK
            if e["state"] == 0:
                e["thr"] = 0.0
                if lit and e["ign"] > 0:
                    e["ign"] -= 1
                    e.update(state=1, t=0.0)
            elif e["state"] == 1:
                if not lit:
                    e.update(state=3, t=0.0, frm=e["thr"])
                elif e["t"] < IGNITION_DELAY:
                    e["thr"] = 0.0
                elif e["t"] < IGNITION_DELAY + SPOOL_UP:
                    e["thr"] = MIN_THROTTLE * (e["t"] - IGNITION_DELAY) / SPOOL_UP
                else:
                    e.update(state=2, t=0.0, thr=MIN_THROTTLE)
            elif e["state"] == 2:
                if not lit:
                    e.update(state=3, t=0.0, frm=e["thr"])
                else:
                    tgt = min(max(c, MIN_THROTTLE), 1.0)
                    e["thr"] += min(max(tgt - e["thr"], -THROTTLE_RATE * TICK), THROTTLE_RATE * TICK)
            else:
                e["thr"] = e["frm"] * max(1 - e["t"] / SHUTDOWN, 0.0)
                if e["t"] >= SHUTDOWN:
                    e.update(state=0, t=0.0, thr=0.0)
        period_ticks = round(PWM_PERIOD / TICK)
        min_ticks = int(np.ceil(MIN_PULSE / TICK - 1e-9))
        for r_i, r in enumerate(vehicle.RCS):
            duty = 0.0 if timed_out else values[f"rcs/{r}"]
            on_ticks = round(duty * period_ticks)
            on_ticks = 0 if on_ticks < min_ticks else on_ticks
            open_ticks[r_i] += 1 if rcs_tick < on_ticks else 0
        rcs_tick = (rcs_tick + 1) % period_ticks
        state_ticks += 1
        sim_ns = int(round(t * 1e9))
        truth = [sim_ns, int(t * 1e6), 0, 20, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0]
        for j in joints:
            axis = M.T @ urdf[j][0] * (-1 if j == flip_axis else 1)
            truth += list((rest[j] * R.from_rotvec(axis * q[j])).as_quat())
        rows_truth.append(truth)
        if k % 3 == 0:
            for j in joints:
                rows_js.append([0, sim_ns, j, q[j], 0.0, ""])
            st = ([e["state"] for e in engines.values()] + [e["thr"] for e in engines.values()]
                  + [e["thr"] * 934000 for e in engines.values()] + [e["ign"] for e in engines.values()]
                  + list(open_ticks / state_ticks) + [1, 2800, 1200, 60, 0.0 if not timed_out else 1.0, int(timed_out)])
            rows_st.append([0, sim_ns, *st])
            open_ticks[:] = 0
            state_ticks = 0
    # joint velocities from positions (what the GDScript publishes as the per-tick rate)
    return cmds, rows_js, rows_st, rows_truth, joints


def actuators_command_values(cmd):
    from godot_bridge.channel_bridge import command_values
    return command_values(cmd)


def write_recording(path, profile, urdf, **kw):
    cmds, rows_js, rows_st, rows_truth, joints = simulate(profile, urdf, **kw)
    (path / "actuator").mkdir(parents=True)
    with open(path / "actuator" / "actuator_command.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["recv_ns", "stamp_ns"] + [n.replace("/", ".") for n in vehicle.COMMAND_NAMES])
        for t, c in cmds:
            w.writerow([0, int(round(t * 1e9)), *actuators_command_values(c)])
    with open(path / "actuator" / "actuator_state.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["recv_ns", "stamp_ns"] + [n.replace("/", ".") for n in vehicle.STATE_NAMES])
        w.writerows(rows_st)
    # velocities: finite differences per joint, like the per-tick rate Godot publishes
    by_joint = {}
    for r in rows_js:
        by_joint.setdefault(r[2], []).append(r)
    with open(path / "joint_states.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["recv_ns", "stamp_ns", "name", "position", "velocity", "effort"])
        for j, rs in by_joint.items():
            for a, b in zip([rs[0]] + rs[:-1], rs):
                dt = (b[1] - a[1]) * 1e-9 or 1.0
                w.writerow([0, b[1], j, b[3], (b[3] - a[3]) / dt, ""])
    header = ["sim_ns", "ticks_usec", "px", "py", "pz", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz"]
    for j in joints:
        header += [f"{j[:-len('_joint')]}_link.local_q{c}" for c in "xyzw"]
    with open(path / "godot_truth.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows_truth)
    (path / "godot_meta.json").write_text(json.dumps({"physics_ticks_per_second": 300, "default_gravity": 9.8,
                                                      "sensors": []}))
    return Recording(path)


@pytest.fixture(scope="module")
def urdf():
    return actuators.load_urdf_joints()


def test_correct_recording_passes(tmp_path, urdf):
    report = actuators.run(write_recording(tmp_path / "ok", "surfaces", urdf), None)
    print(report.text)
    assert not report.failures


def test_static_fire_timings(tmp_path, urdf):
    report = actuators.run(write_recording(tmp_path / "fire", "static_fire", urdf), None)
    print(report.text)
    assert not report.failures
    assert "center: 2 ignitions (ignitions left 4 -> 2)" in report.text
    assert "outer_px: 1 ignitions" in report.text


def test_flipped_axis_fails(tmp_path, urdf):
    report = actuators.run(write_recording(tmp_path / "flip", "surfaces", urdf,
                                           flip_axis="grid_fin_py_joint"), None)
    assert any("grid_fin_py_joint" in f and "FAIL" in f for f in report.failures)


def test_rate_limit_violation_fails(tmp_path, urdf):
    report = actuators.run(write_recording(tmp_path / "fast", "surfaces", urdf, rate_scale=1.5), None)
    assert any("rate" in f or "FAIL" in f for f in report.failures)
