"""Guidance laws shared by the hop and the full mission (ROS-free).

ZEM/ZEV feedback guidance (Ebrahimi, Furfaro et al.): the energy-optimal acceleration that
takes the vehicle from (r, v) to (r_f, v_f) in t_go under constant gravity is
    a = 6 ZEM / t_go^2 - 2 ZEV / t_go,
    ZEM = r_f - (r + v t_go + g t_go^2 / 2),   ZEV = v_f - (v + g t_go),
where a is the acceleration the engines must add (the specific force) and g = (0, 0, -g).
Re-evaluated every guidance step with a shrinking t_go, it is a closed-loop law; along the
nominal arc the commanded acceleration varies linearly in time, from a(0) above to
a(t_go) = -6 ZEM / t_go^2 + 4 ZEV / t_go.

Hoverslam: the vehicle cannot hover, so the landing burn is timed by integrating the fall
forward through the engine's start-up transient (rocket_common.vehicle) at a planned
mid-range throttle, then flown with constant deceleration to go, a = (v^2 - v_td^2) / 2h,
plus a horizontal ZEM/ZEV divert onto the pad with the remaining burn time as t_go.
"""

import math

import numpy as np

from rocket_common import vehicle as v

GRAVITY = 9.8           # Godot's project gravity (physics/3d/default_gravity)


def zem_zev(r, vel, r_f, v_f, t_go, g=GRAVITY):
    """Specific force [m/s^2] that brings (r, vel) to (r_f, v_f) in t_go seconds."""
    t = max(float(t_go), 1e-3)
    gv = np.array([0.0, 0.0, -g])
    zem = np.asarray(r_f, float) - (np.asarray(r, float) + np.asarray(vel, float) * t + 0.5 * gv * t * t)
    zev = np.asarray(v_f, float) - (np.asarray(vel, float) + gv * t)
    return 6.0 * zem / (t * t) - 2.0 * zev / t


def zem_zev_end(r, vel, r_f, v_f, t_go, g=GRAVITY):
    """Specific force the same arc ends with (a(t_go))."""
    t = max(float(t_go), 1e-3)
    gv = np.array([0.0, 0.0, -g])
    zem = np.asarray(r_f, float) - (np.asarray(r, float) + np.asarray(vel, float) * t + 0.5 * gv * t * t)
    zev = np.asarray(v_f, float) - (np.asarray(vel, float) + gv * t)
    return -6.0 * zem / (t * t) + 4.0 * zev / t


def choose_t_go(r, vel, r_f, v_f, f_max, f_min=0.0, t_min=3.0, t_max=60.0, g=GRAVITY, fraction=0.7):
    """Shortest t_go whose arc never asks for more than `fraction` of f_max and, where
    possible, never less than f_min at its start (an engine cannot throttle below minimum)."""
    best = None
    for t in np.arange(t_min, t_max, 0.25):
        a0 = float(np.linalg.norm(zem_zev(r, vel, r_f, v_f, t, g)))
        a1 = float(np.linalg.norm(zem_zev_end(r, vel, r_f, v_f, t, g)))
        if max(a0, a1) <= fraction * f_max:
            if a0 >= f_min:
                return float(t)
            if best is None:
                best = float(t)
    return best if best is not None else float(t_max)


def thrust_limits(s, msl_origin_m, n_engines=1):
    """(f_min, f_max) specific force [m/s^2] available now from n engines."""
    m, _ = v.mass_properties(s.lox_kg, s.rp1_kg, s.rcs_gas_kg)
    p = v.ambient_pressure(msl_origin_m + float(s.position[2]))
    return (n_engines * v.engine_thrust(v.MIN_THROTTLE, p) / m, n_engines * v.engine_thrust(1.0, p) / m)


def feet_height(s):
    return float(s.position[2]) + v.FEET_BOTTOM_Z


def predict_burn_end_height(s, throttle_plan, touchdown_speed, msl_origin_m, g=GRAVITY, dt=0.01):
    """Height of the feet when the vehicle would reach touchdown speed if the landing burn
    were commanded now at throttle_plan (through the engine start-up transient)."""
    m, _ = v.mass_properties(s.lox_kg, s.rp1_kg, s.rcs_gas_kg)
    h, vz, t = feet_height(s), float(s.velocity[2]), 0.0
    while vz < -touchdown_speed and t < 60.0:
        p = v.ambient_pressure(msl_origin_m + h - v.FEET_BOTTOM_Z)
        thr = v.startup_throttle(t, throttle_plan)
        vz += (v.engine_thrust(thr, p) / m - g) * dt
        h += vz * dt
        m = max(m - v.mass_flow(thr) * dt, v.DRY_MASS_KG)
        t += dt
        if vz > 0.0:
            break
    return h


def ballistic_impact_xy(s, g=GRAVITY):
    """Where the feet would reach the pad level in free fall (no drag)."""
    h = max(feet_height(s), 0.0)
    vz = float(s.velocity[2])
    t = (vz + math.sqrt(vz * vz + 2.0 * g * h)) / g
    return np.asarray(s.position[:2], float) + np.asarray(s.velocity[:2], float) * t


# The horizontal loop acts through the attitude loop (tilting the thrust), which a 40 m
# vehicle on a +-5 deg gimbal closes in roughly a second; the horizontal time constants
# below stay well above that, so the divert does not chase the attitude.
FOOT_RADIUS_M = 4.5          # foot pads from the axis
DIVERT_TAU_V_S = 1.5        # horizontal velocity tracking time constant
DIVERT_TAU_P_S = 3.0        # position -> velocity time constant
DIVERT_MAX_SPEED = 4.0      # horizontal speed the divert may command [m/s]


def landing_burn_force(s, target_xy, touchdown_speed, max_tilt_rad, g=GRAVITY,
                       terminal_height_m=8.0, terminal_tilt_rad=math.radians(2.0),
                       tau_v=DIVERT_TAU_V_S, tau_p=DIVERT_TAU_P_S, max_speed=DIVERT_MAX_SPEED):
    """Specific force for the landing burn: constant deceleration to go vertically, and a
    horizontal velocity loop whose reference closes the position error to target_xy. The
    position term fades out over the last (tau_v + tau_p) seconds before the terminal gate
    so the horizontal velocity is nulled by then: a slow touchdown upright matters more than
    the last metres of offset. Below terminal_height_m only the horizontal velocity is damped,
    within terminal_tilt_rad."""
    # height of the lowest foot: a tilted vehicle lands on one foot first
    tilt = math.acos(max(-1.0, min(1.0, float(np.asarray(s.rotation)[2, 2]))))
    h, vz = feet_height(s) - FOOT_RADIUS_M * math.sin(tilt), float(s.velocity[2])
    if -vz > touchdown_speed:
        a_req = (vz * vz - touchdown_speed ** 2) / (2.0 * max(h, 0.3))
    else:
        a_req = -g                                 # slower than touchdown speed: least thrust
    f_up = max(g + a_req, 0.0)
    vh = np.asarray(s.velocity[:2], float)
    if h > terminal_height_m:
        v_gate = math.sqrt(touchdown_speed ** 2 + 2.0 * max(a_req, 0.0) * terminal_height_m)
        t_gate = 2.0 * (h - terminal_height_m) / max(-vz + v_gate, 0.5)
        fade = min(max((t_gate - tau_v) / tau_p, 0.0), 1.0)
        dx = np.asarray(target_xy, float) - np.asarray(s.position[:2], float)
        v_ref = dx / tau_p * fade
        n = float(np.linalg.norm(v_ref))
        if n > max_speed:
            v_ref *= max_speed / n
        a_h = (v_ref - vh) / tau_v
        tilt = max_tilt_rad
    else:
        a_h = -vh / tau_v
        tilt = terminal_tilt_rad
    limit = max(f_up, g) * math.tan(tilt)
    n = float(np.linalg.norm(a_h))
    if n > limit:
        a_h *= limit / n
    return np.array([a_h[0], a_h[1], f_up])


def soft_cutoff(s, touchdown_speed, soft_drop_speed, g=GRAVITY):
    """True when the vehicle has slowed below touchdown speed and dropping from here lands softly."""
    h, vz = feet_height(s), float(s.velocity[2])
    return -vz <= touchdown_speed and vz * vz + 2.0 * g * h <= soft_drop_speed ** 2
