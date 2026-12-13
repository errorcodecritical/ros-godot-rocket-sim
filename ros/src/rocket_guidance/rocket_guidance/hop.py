"""Hop guidance (Grasshopper-style): lift off, coast to an apex height over the pad,
fall, and land with a single-engine hoverslam. Pure Python; hop_node.py is the ROS wrapper.

The vehicle cannot hover (one engine at minimum throttle exceeds its weight), so, like a
Falcon 9 landing, the landing burn is timed to bring it to touchdown speed exactly at the pad:
  ignition   the fall is integrated forward through the engine's start-up (ignition delay,
             spool-up, throttle slew: rocket_common.vehicle) at the planned mid-range
             throttle; ignite when the predicted height at touchdown speed reaches the margin;
  burn       constant-deceleration-to-go: a = (v^2 - v_td^2) / 2h, which corrects itself
             when behind (more thrust) or ahead (less), with mid-range throttle margin, and a
             horizontal ZEM/ZEV divert onto the pad (wind drift during the coast);
  cut-off    when the feet reach the pad, or just above it if the vehicle has slowed below
             touchdown speed and the remaining drop lands softly (it cannot hover).
Ascent: constant thrust-to-weight until the speed would coast exactly to the apex
(accounting for the shutdown tail-off). Horizontal position is held over the pad by tilting
the thrust vector (PD, limited); while coasting the RCS keeps the vehicle upright.
Heights are of the foot pads above the pad surface (map z = 0).
"""

import math
from dataclasses import dataclass

import numpy as np

from rocket_common import vehicle as v

from rocket_control.attitude_control import GuidanceSetpoint, VehicleState

from rocket_guidance import laws

# rocket_interfaces/MissionStatus phases
IDLE, ASCENT, COAST, LANDING_BURN, LANDED, ABORT = 0, 1, 2, 6, 7, 8
PHASE_NAMES = {IDLE: "IDLE", ASCENT: "ASCENT", COAST: "COAST", LANDING_BURN: "LANDING_BURN",
               LANDED: "LANDED", ABORT: "ABORT"}


@dataclass
class HopConfig:
    apex_height_m: float = 100.0
    gravity: float = 9.8                    # Godot's project gravity
    ascent_twr: float = 1.8                 # thrust-to-weight during ascent
    landing_throttle_plan: float = 0.55     # throttle the landing burn is planned at
    touchdown_speed: float = 1.5
    engine_shutdown_s: float = v.SHUTDOWN_S
    landing_margin_m: float = 4.0           # predicted height at touchdown speed when igniting
    soft_drop_speed: float = 2.5            # low cut-off allowed if the free fall stays below this
    lateral_tau_v_s: float = laws.DIVERT_TAU_V_S   # horizontal velocity loop (ascent)
    lateral_tau_p_s: float = laws.DIVERT_TAU_P_S   # position -> velocity reference
    max_lateral_accel: float = 1.5
    max_tilt_deg: float = 15.0
    prepoint_lead_s: float = 1.5     # start pointing along the burn force this long before ignition
    contact_height_m: float = 0.15
    settle_s: float = 2.0
    legs_stow_height_m: float = 15.0
    legs_stow_min_apex_m: float = 80.0
    msl_origin_m: float = 3.0


class HopGuidance:
    def __init__(self, cfg=None):
        self.cfg = cfg or HopConfig()
        self.phase = IDLE
        self.t0 = None
        self.phase_t0 = 0.0
        self.heading = None
        self.target_xy = np.zeros(2)
        self.a_plan = None
        self._legs = True                   # commanded leg state (deployed on the pad)
        self.result = {}
        self.events = []          # (t, text)
        self.done = False
        self._prop0 = None
        self._apex = 0.0

    # ---------------------------------------------------------------- helpers
    def _set_phase(self, t, phase, note=""):
        self.phase = phase
        self.phase_t0 = t
        self.events.append((t, f"{PHASE_NAMES[phase]}{': ' + note if note else ''}"))

    def height(self, s):
        return float(s.position[2]) + v.FEET_BOTTOM_Z

    def _lateral(self, s, t_rest=0.0):
        """Lateral acceleration for the ascent: a horizontal velocity loop whose reference
        carries the vehicle onto the target by the end of the flight (t_rest seconds from now,
        most of it unpowered), so the coast does not turn leftover velocity into offset.
        Time constants stay above the attitude loop's: the thrust is tilted by the gimbal,
        which takes about a second to rotate the vehicle."""
        c = self.cfg
        dx = self.target_xy - s.position[:2]
        v_ref = dx / (t_rest + c.lateral_tau_p_s)
        a = (v_ref - s.velocity[:2]) / c.lateral_tau_v_s
        n = np.linalg.norm(a)
        return a * (c.max_lateral_accel / n) if n > c.max_lateral_accel else a

    def _attitude(self):
        return np.column_stack([self.heading, np.cross([0.0, 0.0, 1.0], self.heading), [0.0, 0.0, 1.0]])

    def _thrust(self, s, f_up, t_rest=0.0):
        f = np.array([*self._lateral(s, t_rest), max(f_up, 0.0)])
        return GuidanceSetpoint(mode=1, engine_mask=1, specific_force=f, attitude=self._attitude(),
                                max_tilt_rad=math.radians(self.cfg.max_tilt_deg), legs_deploy=self._legs)

    def _coast(self):
        return GuidanceSetpoint(mode=0, engine_mask=0, attitude=self._attitude(), legs_deploy=self._legs)

    def _attitude_along(self, f):
        """Attitude with the thrust axis along f (tilt-limited) and the hop heading."""
        z = np.asarray(f, float)
        n = float(np.linalg.norm(z))
        z = z / n if n > 1e-6 else np.array([0.0, 0.0, 1.0])
        tilt = math.acos(max(-1.0, min(1.0, z[2])))
        lim = math.radians(self.cfg.max_tilt_deg)
        if tilt > lim:
            hz = np.array([z[0], z[1], 0.0]) / max(math.sin(tilt), 1e-9)
            z = np.array([0.0, 0.0, 1.0]) * math.cos(lim) + hz * math.sin(lim)
        x = self.heading - z * float(self.heading @ z)
        x /= np.linalg.norm(x)
        return np.column_stack([x, np.cross(z, x), z])

    def _landing_force(self, s):
        c = self.cfg
        return laws.landing_burn_force(s, self.target_xy, c.touchdown_speed, math.radians(c.max_tilt_deg), c.gravity)

    def predict_burn_end_height(self, s):
        """Height at which the vehicle would reach touchdown speed if the landing burn were
        commanded now at the planned throttle (through the engine's start-up transient)."""
        c = self.cfg
        return laws.predict_burn_end_height(s, c.landing_throttle_plan, c.touchdown_speed, c.msl_origin_m, c.gravity)

    def _plan_accel(self, s):
        """Net upward deceleration at the planned landing throttle, for the current mass."""
        m, _ = v.mass_properties(s.lox_kg, s.rp1_kg, s.rcs_gas_kg)
        p = v.ambient_pressure(self.cfg.msl_origin_m + float(s.position[2]))
        return v.engine_thrust(self.cfg.landing_throttle_plan, p) / m - self.cfg.gravity

    # ---------------------------------------------------------------- step
    def step(self, t, s: VehicleState):
        """Guidance setpoint for time t [s] and state s."""
        c = self.cfg
        if self.t0 is None:
            self.t0 = t
            self.phase_t0 = t
            x = s.rotation[:, 0].copy()
            x[2] = 0.0
            self.heading = x / np.linalg.norm(x) if np.linalg.norm(x) > 1e-6 else np.array([1.0, 0.0, 0.0])
            self._prop0 = s.lox_kg + s.rp1_kg
            self.events.append((t, f"IDLE: on the pad, h {self.height(s):.2f} m"))
        h, vz = self.height(s), float(s.velocity[2])
        self._apex = max(self._apex, h)
        # legs: stowed on the way up (only for hops high enough to deploy them again in time:
        # the hinges take 5 s), deployed from the apex on
        if self.phase in (ASCENT, COAST) and vz > 0.0 and h > c.legs_stow_height_m \
                and c.apex_height_m >= c.legs_stow_min_apex_m:
            self._legs = False
        elif vz <= 0.0 or self.phase not in (IDLE, ASCENT, COAST):
            self._legs = True

        if self.phase == IDLE:
            if t - self.t0 < c.settle_s:
                return self._coast()
            self._set_phase(t, ASCENT, f"apex target {c.apex_height_m:.0f} m")

        if self.phase == ASCENT:
            f_up = c.ascent_twr * c.gravity
            v_needed = math.sqrt(2.0 * c.gravity * max(c.apex_height_m - h, 0.0))
            tail = 0.5 * f_up * c.engine_shutdown_s           # speed gained during the tail-off
            if (vz > 0.0 and vz + tail >= v_needed) or h >= c.apex_height_m:
                self._set_phase(t, COAST, f"engine cut-off at h {h:.1f} m, v {vz:.1f} m/s")
                return self._coast()
            g = c.gravity
            t_rest = (max(v_needed - vz, 0.0) / max(f_up - g, 0.5) + v_needed / g
                      + math.sqrt(2.0 * c.apex_height_m / g))
            return self._thrust(s, f_up, t_rest)

        if self.phase == COAST:
            if vz < 0.0:
                h_end = self.predict_burn_end_height(s)
                if h_end <= c.landing_margin_m:
                    self.a_plan = self._plan_accel(s)
                    self._set_phase(t, LANDING_BURN, f"ignition at h {h:.1f} m, v {vz:.1f} m/s, "
                                                     f"predicted h {h_end:.1f} m at touchdown speed")
            if self.phase == COAST:
                sp = self._coast()
                # Falling: pre-point the thrust axis along the landing-burn force with RCS so the
                # divert starts at ignition instead of after the gimbal has rotated the vehicle.
                if vz < 0.0 and h_end - c.landing_margin_m < c.prepoint_lead_s * -vz:
                    sp.attitude = self._attitude_along(self._landing_force(s))
                return sp

        if self.phase == LANDING_BURN:
            if h <= c.contact_height_m:
                self._touchdown(t, s)
                return self._coast()
            if vz > 0.5:
                self._set_phase(t, ABORT, f"climbing during the landing burn at h {h:.1f} m; engine cut")
                self.result.update(success=False, message="landing burn overshoot")
                self.done = True
                return self._coast()
            if laws.soft_cutoff(s, c.touchdown_speed, c.soft_drop_speed, c.gravity):
                self._set_phase(t, LANDING_BURN, f"low cut-off at h {h:.2f} m, v {vz:.2f} m/s")
                return self._coast()
            f = self._landing_force(s)
            return GuidanceSetpoint(mode=1, engine_mask=1, specific_force=f, attitude=self._attitude(),
                                    max_tilt_rad=math.radians(c.max_tilt_deg), legs_deploy=self._legs)

        if self.phase == LANDED:
            if t - self.phase_t0 > 2.0:
                self.done = True
            return self._coast()

        return self._coast()

    def _touchdown(self, t, s):
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(s.rotation[2, 2])))))
        offset = float(np.linalg.norm(s.position[:2] - self.target_xy))
        self.result = {
            "success": abs(float(s.velocity[2])) < 3.0 and tilt < 5.0 and offset < 10.0,
            "apex_m": self._apex, "touchdown_speed_mps": -float(s.velocity[2]),
            "lateral_speed_mps": float(np.linalg.norm(s.velocity[:2])), "landing_offset_m": offset,
            "tilt_deg": tilt, "propellant_used_kg": self._prop0 - (s.lox_kg + s.rp1_kg),
        }
        self._set_phase(t, LANDED, ", ".join(f"{k} {val:.2f}" if isinstance(val, float) else f"{k} {val}"
                                             for k, val in self.result.items()))
