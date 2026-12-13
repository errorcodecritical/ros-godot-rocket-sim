"""Full-mission guidance (ROS-free): lift off, meet the target at the apex, return, land.

The profile is shaped by what this vehicle can do at low altitude in sea-level air:
  - the engine cannot throttle below ~1.4 g at the 7 t load, so slow powered flight is
    impossible: the burns are short and free-fall arcs do the travelling;
  - nose-first flight is aerodynamically unstable (centre of mass below the centre of
    pressure) and the body's moment grows with airspeed squared: at 80 m/s a 20 deg angle of
    attack already exceeds what gimbal and RCS together hold. Engine-first flight is stable;
  - the RCS (10 kN, Isp 60 s, 150 kg) cannot pay for large rotations, and the grid fins at
    these speeds (20-50 m/s) give only tens of kN m: big rotations come from the gimbal while
    the engine burns, or from the airflow.

  IDLE          settle on the pad.
  ASCENT        one burn at minimum throttle (ascent_twr), vertical to clear the pad, then a
                horizontal velocity loop towards the velocity whose free-fall arc peaks at the
                target (burn time solved from the cut-off condition, a drag allowance on top),
                the thrust kept in an airspeed-dependent cone around the velocity, and the last
                upright_before_cutoff_s flown upright: the velocity then leads the nose, and in
                the coast the airflow tips the nose back towards the pad, for free.
  COAST         engines off (drift: fins damp), climb to the apex = closest approach.
  BOOSTBACK     second ignition, if the predicted landing point is off the pad: thrust tilted
                towards the pad (rate-limited from the attitude the vehicle has) until the
                predicted landing point - free fall with drag, then a retrograde landing burn
                (predict_impact_xy) - sits boostback_overshoot_m past the pad.
  DESCENT       engines off, drift: the airflow turns the vehicle engine-first, fins damp the
                swing; for the last prealign_lead_s the RCS lines the thrust axis up with the
                burn's initial direction (the gimbal cannot stop a swing once lit).
  LANDING_BURN  third ignition. Fast: retrograde braking (gravity turn), vertical part from the
                hoverslam law. Below retro_speed: the shared law (rocket_guidance.laws) with a
                horizontal velocity loop. Both steer on the velocity attitude_lead_s ahead,
                since the thrust axis takes seconds to swing.
  LANDED / ABORT

Ground guard: after the ascent, the landing burn starts as soon as the predicted burn-end
height reaches the margin, whatever else is going on (a boostback simply continues as it).

check_envelope() says which goals the vehicle can fly (range, altitude). abort_to_land() (a
cancelled goal) skips the target: it cuts the ascent and flies the return from there.
"""

import copy
import math
from dataclasses import dataclass, field

import numpy as np

from rocket_common import vehicle as v
from rocket_control.attitude_control import GuidanceSetpoint
from rocket_guidance import laws

# rocket_interfaces/MissionStatus phase values
IDLE, ASCENT, COAST, FLIP, BOOSTBACK, DESCENT, LANDING_BURN, LANDED, ABORT = range(9)
PHASE_NAMES = {IDLE: "IDLE", ASCENT: "ASCENT", COAST: "COAST", FLIP: "FLIP", BOOSTBACK: "BOOSTBACK",
               DESCENT: "DESCENT", LANDING_BURN: "LANDING_BURN", LANDED: "LANDED", ABORT: "ABORT"}

UP = np.array([0.0, 0.0, 1.0])
MAX_IGNITIONS = 4            # rocket_actuators.gd: ignitions available per flight
# Legs: deployed on the pad, stowed once clear of it (LEGS_STOW_HEIGHT_M), deployed again from
# the apex on (boostback, fall, landing burn: 10+ s before touchdown against the 5 s the hinges
# take), and on any abort. rocket_actuators.gd moves them at its hinge rate limit.
LEGS_STOW_HEIGHT_M = 15.0


@dataclass
class MissionConfig:
    target_xy: np.ndarray = field(default_factory=lambda: np.zeros(2))
    target_altitude_m: float = 300.0        # map z of the vehicle origin (base_link) at the apex
    tolerance_m: float = 25.0
    # surface wind (east, north) [m/s] from the pad's anemometer, as given with the goal; the
    # landing-point predictor flies the free fall in air moving at this speed (no in-flight
    # wind estimate yet)
    wind_xy: np.ndarray = field(default_factory=lambda: np.zeros(2))
    msl_origin_m: float = 3.0
    gravity: float = laws.GRAVITY
    settle_s: float = 2.0
    # ascent
    clear_height_m: float = 20.0            # vertical rise before any steering
    ascent_twr: float = 1.0                 # specific force [g]; below the engine minimum = minimum
    steer_tau_s: float = 2.5                # horizontal velocity loop of the ascent
    upright_before_cutoff_s: float = 2.0    # thrust vertical for the last seconds of the ascent
    ascent_drag_factor: float = 1.4         # horizontal velocity plan inflation for drag losses
    ascent_max_tilt_deg: float = 25.0
    steer_rate_deg_s: float = 5.0           # how fast the commanded thrust direction may turn
    # aerodynamic limit on the angle between thrust (nose) and velocity during the ascent:
    # body moment ~ aero_moment_coeff * V^2 * sin(alpha), allowed up to aero_moment_allow
    aero_moment_coeff: float = 330.0        # [N m s^2/m^2], fitted to the Godot body model
    aero_moment_allow: float = 250e3        # [N m]
    # return
    abort_boostback_skip_m: float = 40.0    # aborting: within the pad, the landing burn's divert will do
    boostback_skip_m: float = 15.0          # no boostback if the impact point is this close
    boostback_max_tilt_deg: float = 35.0
    boostback_tau_s: float = 2.0
    boostback_rate_deg_s: float = 10.0      # turn rate of the commanded thrust axis
    boostback_overshoot_m: float = 12.0     # aim point beyond the pad (see _boostback)
    boostback_cutoff_m: float = 5.0         # predicted impact error at which the burn ends
    boostback_reserve: float = 1.3          # landing-propellant estimate times this stays in the tanks
    # landing
    landing_throttle_plan: float = 0.55
    touchdown_speed: float = 1.5
    landing_margin_m: float = 4.0
    soft_drop_speed: float = 2.5
    landing_max_tilt_deg: float = 35.0      # retrograde braking limit while fast
    prealign_lead_s: float = 3.0            # RCS lines up for the landing burn this long before it
    retro_speed: float = 12.0               # above this the landing burn brakes retrograde
    retro_tilt_per_mps: float = 2.0         # retro braking tilt limit per m/s of horizontal speed [deg]
    foot_radius_m: float = 4.5              # foot pads from the axis (contact of a tilted vehicle)
    attitude_lead_s: float = 1.5            # landing burn steers on the velocity this far ahead
    landing_tau_v_s: float = 2.5            # horizontal velocity loop once slow
    contact_height_m: float = 0.15
    # touchdown acceptance (legs) and the envelope goals are accepted in
    safe_vertical_mps: float = 3.0
    safe_lateral_mps: float = 2.5
    safe_tilt_deg: float = 8.0
    pad_accuracy_m: float = 20.0            # LZ-1 is 43 m in radius
    max_range_m: float = 200.0
    min_altitude_m: float = 250.0
    max_altitude_m: float = 600.0
    drag_area_m2: float = 20.0              # Cd*A, engine-first, for the impact predictor


def _unit(x, fallback=UP):
    n = float(np.linalg.norm(x))
    return np.asarray(x, float) / n if n > 1e-9 else np.asarray(fallback, float)


def _limit_cone(direction, axis, max_angle):
    """Rotate unit `direction` towards unit `axis` until it is within max_angle of it."""
    c = float(np.clip(direction @ axis, -1.0, 1.0))
    ang = math.acos(c)
    if ang <= max_angle:
        return direction
    perp = direction - axis * c
    perp = _unit(perp, np.cross(axis, [1.0, 0.0, 0.0]) if abs(axis[0]) < 0.9 else np.cross(axis, [0.0, 1.0, 0.0]))
    return axis * math.cos(max_angle) + perp * math.sin(max_angle)


def _limit_tilt(direction, max_tilt):
    return _limit_cone(_unit(direction), UP, max_tilt)


def predict_impact_xy(s, drag_area_m2, msl_origin_m, g=laws.GRAVITY, dt=0.05,
                      throttle_plan=None, touchdown_speed=1.5, retro_tilt_deg=35.0, wind_xy=(0.0, 0.0)):
    """Where the vehicle comes to rest at pad level: free fall engine-first with drag (point
    mass, in air moving at wind_xy) and, if throttle_plan is given, a retrograde landing burn
    lit when a constant deceleration at that throttle would just stop it (engine start-up
    delay included)."""
    wind = np.array([float(wind_xy[0]), float(wind_xy[1]), 0.0])
    m, _ = v.mass_properties(s.lox_kg, s.rp1_kg, s.rcs_gas_kg)
    r = np.asarray(s.position, float).copy()
    vel = np.asarray(s.velocity, float).copy()
    t, burn_t = 0.0, None
    start = v.IGNITION_DELAY_S + 0.5 * v.SPOOL_UP_S
    while r[2] + v.FEET_BOTTOM_Z > 0.0 and t < 120.0:
        alt = msl_origin_m + r[2]
        p_amb = v.ambient_pressure(alt)
        rho = p_amb / (287.053 * (288.15 - 0.0065 * max(alt, 0.0)))
        air = vel - wind
        a = -0.5 * rho * drag_area_m2 * float(np.linalg.norm(air)) * air / m
        a[2] -= g
        h = r[2] + v.FEET_BOTTOM_Z
        if throttle_plan is not None:
            f_plan = v.engine_thrust(throttle_plan, p_amb) / m
            if burn_t is None and vel[2] < 0.0:
                # the vertical deceleration a plan-throttle burn gives along the retrograde
                a_up = f_plan * float(_limit_tilt(-vel, math.radians(retro_tilt_deg))[2]) - g
                h_lit = h + vel[2] * start                       # where the engine is really on
                if a_up > 0.0 and vel[2] * vel[2] - touchdown_speed ** 2 >= 2.0 * a_up * max(h_lit, 0.1):
                    burn_t = t
            if burn_t is not None and t - burn_t >= start:
                if vel[2] >= -touchdown_speed:
                    break
                d = _limit_tilt(-vel, math.radians(retro_tilt_deg))
                a = a + f_plan * d
        vel += a * dt
        r += vel * dt
        t += dt
    return r[:2]


ENVELOPE_EPS_M = 0.01


def check_envelope(cfg):
    """(ok, reason) for a goal: what the vehicle can fly with the propellant it carries and
    the authority it has at low altitude (see the module docstring)."""
    rng = float(np.linalg.norm(cfg.target_xy))
    alt = float(cfg.target_altitude_m)
    # goals arrive as latitude/longitude/altitude: the round trip from the operator's map
    # frame leaves sub-millimetre errors, so a target exactly on a limit must not be refused
    eps = ENVELOPE_EPS_M
    if rng > cfg.max_range_m + eps:
        return False, f"target {rng:.0f} m from the pad, more than the {cfg.max_range_m:.0f} m the return can fly"
    if alt < cfg.min_altitude_m - eps or alt > cfg.max_altitude_m + eps:
        return False, (f"target altitude {alt:.0f} m above the pad outside {cfg.min_altitude_m:.0f}-"
                       f"{cfg.max_altitude_m:.0f} m")
    if cfg.tolerance_m <= 0.0:
        return False, "tolerance must be positive"
    return True, ""


class MissionGuidance:
    def __init__(self, cfg=None):
        self.cfg = cfg or MissionConfig()
        self.target_xy = np.asarray(self.cfg.target_xy, float)
        self.target = np.array([*self.target_xy, float(self.cfg.target_altitude_m)])
        self.phase = IDLE
        self.phase_t0 = 0.0
        self.t0 = None
        self.heading = None
        self.events = []
        self.result = {}
        self.done = False
        self.aborting = False
        self.abort_reason = ""
        self._prop0 = None
        self._target_miss = math.inf
        self._apex = -math.inf
        self.ignitions = 0
        self._boostback_dir = None
        self._f_dir = None
        self._legs = True                           # commanded leg state (deployed on the pad)

    # ------------------------------------------------------------------ helpers
    def _set_phase(self, t, phase, note=""):
        self.phase = phase
        self.phase_t0 = t
        self.events.append((t, f"{PHASE_NAMES[phase]}{': ' + note if note else ''}"))

    @staticmethod
    def height(s):
        return laws.feet_height(s)

    def target_error(self, s):
        return float(np.linalg.norm(np.asarray(s.position, float) - self.target))

    @property
    def target_miss_m(self):
        return self._target_miss

    def _attitude(self, z):
        z = _unit(z)
        x = self.heading - z * float(self.heading @ z)
        if np.linalg.norm(x) < 1e-6:
            x = np.cross([0.0, 1.0, 0.0], z)
        x = _unit(x)
        return np.column_stack([x, np.cross(z, x), z])

    def _coast(self, z=None, s=None):
        if z is None:
            z = s.rotation[:, 2] if s is not None else UP     # hold what we have (no gas spent)
        return GuidanceSetpoint(mode=0, engine_mask=0, attitude=self._attitude(z), legs_deploy=self._legs)

    def _drift(self):
        """Engines off, attitude free; the RCS only brakes large body rates."""
        return GuidanceSetpoint(mode=2, engine_mask=0, attitude=self._attitude(UP), legs_deploy=self._legs)

    def _thrust(self, f, max_tilt_rad):
        f = np.asarray(f, float)
        return GuidanceSetpoint(mode=1, engine_mask=1, specific_force=f, attitude=self._attitude(f),
                                max_tilt_rad=max_tilt_rad, legs_deploy=self._legs)

    def predicted_impact_xy(self, s):
        c = self.cfg
        return predict_impact_xy(s, c.drag_area_m2, c.msl_origin_m, c.gravity,
                                 throttle_plan=c.landing_throttle_plan, touchdown_speed=c.touchdown_speed,
                                 retro_tilt_deg=c.landing_max_tilt_deg, wind_xy=c.wind_xy)

    def landing_reserve_kg(self, s):
        """Propellant the landing burn needs from a free fall out of the current state."""
        c = self.cfg
        h = max(self.height(s), 0.0)
        vz = float(s.velocity[2])
        v_fall = math.sqrt(vz * vz + 2.0 * c.gravity * h) if vz < 0 or h > 0 else 0.0
        v_fall = min(v_fall, math.sqrt(2.0 * c.gravity * h + vz * vz))
        dv = v_fall + float(np.linalg.norm(s.velocity[:2])) + 0.3 * v_fall   # + gravity loss
        m, _ = v.mass_properties(s.lox_kg, s.rp1_kg, s.rcs_gas_kg)
        return m * (1.0 - math.exp(-dv / (v.ISP_VAC_S * v.G0)))

    def _ground_guard(self, t, s, note):
        """Start the landing burn if waiting any longer would be too late."""
        c = self.cfg
        if float(s.velocity[2]) >= 0.0:
            return False
        h_end = laws.predict_burn_end_height(s, c.landing_throttle_plan, c.touchdown_speed,
                                             c.msl_origin_m, c.gravity)
        if h_end > c.landing_margin_m:
            return False
        if self.phase != BOOSTBACK:
            self.ignitions += 1
        self._f_dir, self._f_t = np.asarray(s.rotation[:, 2], float).copy(), t
        if not getattr(s, "legs_deployed", True):
            self.events.append((t, "WARNING: landing burn with the legs not yet fully deployed"))
        self._set_phase(t, LANDING_BURN, f"{note} at h {self.height(s):.1f} m, v {s.velocity[2]:.1f} m/s, "
                                         f"predicted h {h_end:.1f} m at touchdown speed")
        return True

    # ------------------------------------------------------------------ abort
    def abort_to_land(self, t, s, reason):
        """Give up on the target and fly home (or as close as the propellant allows)."""
        if self.done or self.aborting:
            return
        self.aborting = True
        self.abort_reason = reason
        self.events.append((t, f"abort to land: {reason}"))
        if self.phase in (IDLE,):
            self.done = True
            self.result = {"success": False, "target_reached": False, "message": f"aborted on the pad: {reason}"}
        elif self.phase == ASCENT:
            # keep the burn, re-aimed: an arc that peaks over the pad, high enough for a normal
            # landing burn (cutting the engine low and sideways leaves no room to land)
            self.target_xy = np.zeros(2)
            self.target = np.array([0.0, 0.0, max(self.cfg.min_altitude_m, float(s.position[2]) + 30.0)])
            self.events.append((t, f"ASCENT: re-aimed over the pad, apex {self.target[2]:.0f} m"))

    # ------------------------------------------------------------------ phases
    def _ascent(self, t, s):
        """Short burn that sets up a free-fall arc peaking at the target.

        The engine cannot throttle below ~1.4 g at this propellant load, so slow powered flight
        is impossible (the excess would have to go sideways); the burn is short and the arc
        does the rest. The horizontal velocity the arc needs is built early, at low airspeed,
        so at cut-off the body lags the velocity: the airflow then tips the nose back towards
        the pad during the coast, the attitude the boostback starts from, at no gas cost."""
        c = self.cfg
        g = c.gravity
        r, vel = np.asarray(s.position, float), np.asarray(s.velocity, float)
        f_min, f_max = laws.thrust_limits(s, c.msl_origin_m)
        f_mag = min(max(c.ascent_twr * g, f_min), f_max)
        if self.height(s) < c.clear_height_m and t - self.phase_t0 < 8.0:
            self._f_dir, self._f_t = UP.copy(), t
            return self._thrust(UP * f_mag, math.radians(5.0))
        dz = float(self.target[2] - r[2])
        if dz <= 0.0:
            return None
        vz_star = math.sqrt(2.0 * g * dz)                 # free fall from here peaks at the target
        tail = 0.5 * f_min * v.SHUTDOWN_S
        if vel[2] >= vz_star - tail:
            return None
        # burn time left: climbing at the net acceleration a until the free-fall arc peaks at the
        # target, (vz + a tau)^2 = 2 g (dz - vz tau - a tau^2 / 2), then coast vz_c / g
        a = max(f_mag * math.cos(math.radians(5.0)) - g, 0.5)
        vz = float(vel[2])
        qa, qb, qc = a * (a + g), 2.0 * vz * (a + g), vz * vz - 2.0 * g * dz
        t_burn = (-qb + math.sqrt(max(qb * qb - 4.0 * qa * qc, 0.0))) / (2.0 * qa)
        t_left = t_burn + (vz + a * t_burn) / g
        # the drag and the upright end of the burn cost horizontal speed the arc model omits
        vh_star = c.ascent_drag_factor * (self.target_xy - r[:2]) / max(t_left, 1.0)
        # steer on the velocity the vehicle will have once the attitude has followed (lead)
        m, _ = v.mass_properties(s.lox_kg, s.rp1_kg, s.rcs_gas_kg)
        vh_lead = vel[:2] + float(s.center_thrust_n) / m * np.asarray(s.rotation[:2, 2], float) * c.attitude_lead_s
        a_h = (vh_star - vh_lead) / c.steer_tau_s
        if t_burn < c.upright_before_cutoff_s:
            # end the burn upright: the velocity then leads the nose, and in the coast the
            # airflow tips the nose back towards the pad instead of further out
            a_h = np.zeros(2)
        a_h_max = f_mag * math.sin(math.radians(c.ascent_max_tilt_deg))
        n = float(np.linalg.norm(a_h))
        if n > a_h_max:
            a_h *= a_h_max / n
        f = np.array([a_h[0], a_h[1], math.sqrt(max(f_mag * f_mag - float(a_h @ a_h), 0.0))])
        f_dir = _unit(f)
        speed = float(np.linalg.norm(vel))
        if speed > 20.0:
            s_alpha = min(1.0, c.aero_moment_allow / (c.aero_moment_coeff * speed * speed))
            f_dir = _limit_cone(f_dir, _unit(vel), math.asin(s_alpha))
        f_dir = self._rate_limit(f_dir, t)
        return self._thrust(f_dir * f_mag, math.radians(c.ascent_max_tilt_deg))

    def _rate_limit(self, f_dir, t, rate_deg_s=None):
        """Turn the commanded thrust direction at most steer_rate per guidance step: a sudden
        swing saturates the gimbal and the controller pays the rest with RCS gas."""
        if self._f_dir is not None:
            dt = max(t - self._f_t, 0.0)
            rate = self.cfg.steer_rate_deg_s if rate_deg_s is None else rate_deg_s
            f_dir = _limit_cone(f_dir, self._f_dir, math.radians(rate) * dt)
        self._f_dir, self._f_t = f_dir, t
        return f_dir

    def _boostback(self, t, s):
        c = self.cfg
        g = c.gravity
        impact = self.predicted_impact_xy(s)
        # aim a little past the pad: the swing to engine-first and the lagging landing burn take
        # out more horizontal speed than the point-mass predictor knows
        out = _unit(np.array([*np.asarray(s.position[:2], float), 0.0]), np.array([1.0, 0.0, 0.0]))[:2]
        err = -out * c.boostback_overshoot_m - impact
        err_n = float(np.linalg.norm(err))
        prop = s.lox_kg + s.rp1_kg
        if err_n <= c.boostback_cutoff_m:
            return None, f"impact point on the pad ({err_n:.1f} m)"
        if prop < c.boostback_reserve * self.landing_reserve_kg(s):
            return None, f"propellant reserve reached, impact {err_n:.0f} m from the pad"
        if self._boostback_dir is not None and float(err @ self._boostback_dir) < 0.0:
            return None, f"impact point passed the pad ({err_n:.1f} m)"
        if self._boostback_dir is None:
            # direction the impact point has to move, fixed at the start: the burn ends when the
            # impact point crosses the pad along it
            self._f_dir, self._f_t = np.asarray(s.rotation[:, 2], float).copy(), t
            self._boostback_dir = _unit(np.array([err[0], err[1], 0.0]))[:2]
        # horizontal velocity change that moves the impact point by err: the fall time
        h = max(self.height(s), 1.0)
        vz = float(s.velocity[2])
        t_fall = (vz + math.sqrt(vz * vz + 2.0 * g * h)) / g
        dv_h = err / max(t_fall, 1.0)
        f_min, f_max = laws.thrust_limits(s, c.msl_origin_m)
        a_h = dv_h / c.boostback_tau_s
        tilt_max = math.radians(c.boostback_max_tilt_deg)
        # hold altitude roughly (vertical part = gravity), engine minimum sets the floor
        f = np.array([a_h[0], a_h[1], g])
        f_n = float(np.linalg.norm(f))
        if f_n < f_min:
            # stretch the horizontal part so the engine can run at its minimum
            h_need = math.sqrt(max(f_min * f_min - g * g, 0.0))
            f[:2] = _unit(np.array([*a_h, 0.0]))[:2] * h_need
        f_dir = self._rate_limit(_limit_tilt(f, tilt_max), t, c.boostback_rate_deg_s)
        f = f_dir * max(min(float(np.linalg.norm(f)), f_max), f_min)
        return self._thrust(f, tilt_max), None

    def step(self, t, s):
        c = self.cfg
        if self.t0 is None:
            self.t0 = t
            self.phase_t0 = t
            x = np.asarray(s.rotation[:, 0], float).copy()
            x[2] = 0.0
            self.heading = _unit(x, [1.0, 0.0, 0.0])
            self._prop0 = s.lox_kg + s.rp1_kg
            self.events.append((t, f"IDLE: on the pad, target ({self.target[0]:.0f}, {self.target[1]:.0f}, "
                                   f"{self.target[2]:.0f}) m, tolerance {c.tolerance_m:.0f} m"))
        if self.done:
            return self._coast(UP)

        h = self.height(s)
        self._apex = max(self._apex, float(s.position[2]))
        # legs: stowed on the way up, deployed from the apex on (and whenever aborting)
        if self.phase in (ASCENT, COAST) and not self.aborting and h > LEGS_STOW_HEIGHT_M and s.velocity[2] > 0.0:
            self._legs = False
        elif self.phase not in (IDLE, ASCENT, COAST) or self.aborting or s.velocity[2] <= 0.0:
            self._legs = True
        if self.phase in (ASCENT, COAST) and not self.aborting:
            self._target_miss = min(self._target_miss, self.target_error(s))

        if self.phase == IDLE:
            if t - self.t0 < c.settle_s:
                return self._coast(UP)
            self.ignitions += 1
            self._set_phase(t, ASCENT, f"ignition, target {np.linalg.norm(self.target_xy):.0f} m out at "
                                       f"{self.target[2]:.0f} m")

        if self.phase == ASCENT:
            sp = self._ascent(t, s)
            if sp is not None:
                return sp
            self._set_phase(t, COAST, f"engine cut-off at h {h:.1f} m, v ({s.velocity[0]:.1f}, "
                                      f"{s.velocity[1]:.1f}, {s.velocity[2]:.1f}) m/s, "
                                      f"apex in {max(s.velocity[2], 0) / c.gravity:.1f} s")

        if self.phase == COAST:
            if self._ground_guard(t, s, "ground guard: landing burn"):
                pass
            elif s.velocity[2] > 0.0:
                return self._drift()
            else:
                note = (f"apex {s.position[2]:.1f} m, closest approach {self._target_miss:.1f} m"
                        if not self.aborting else "apex (abort)")
                impact = self.predicted_impact_xy(s)
                skip = c.abort_boostback_skip_m if self.aborting else c.boostback_skip_m
                if (float(np.linalg.norm(impact)) > skip and self.ignitions < MAX_IGNITIONS - 1
                        and s.lox_kg + s.rp1_kg > c.boostback_reserve * self.landing_reserve_kg(s)):
                    self.ignitions += 1
                    self._boostback_dir = None
                    self._f_dir = None
                    self._set_phase(t, BOOSTBACK, f"{note}; impact {np.linalg.norm(impact):.0f} m from the pad")
                else:
                    self._set_phase(t, DESCENT, f"{note}; impact {np.linalg.norm(impact):.0f} m from the pad, "
                                                "no boostback")

        if self.phase == BOOSTBACK:
            if self._ground_guard(t, s, "ground guard: boostback becomes the landing burn"):
                pass
            else:
                sp, why = self._boostback(t, s)
                if sp is not None:
                    return sp
                self._set_phase(t, DESCENT, f"boostback cut-off: {why}")

        if self.phase == DESCENT:
            if not self._ground_guard(t, s, "landing burn ignition"):
                h_end = laws.predict_burn_end_height(s, c.landing_throttle_plan, c.touchdown_speed,
                                                     c.msl_origin_m, c.gravity)
                if h_end - c.landing_margin_m < c.prealign_lead_s * -float(s.velocity[2]):
                    # last seconds before ignition: RCS lines the thrust axis up with the burn's
                    # initial direction and kills the engine-first pendulum swing, which the
                    # gimbal alone cannot stop once the engine is lit
                    sp = self._coast(_limit_tilt(-np.asarray(s.velocity, float),
                                                 math.radians(c.landing_max_tilt_deg)))
                    return sp
                return self._drift()

        if self.phase == LANDING_BURN:
            return self._landing_burn(t, s)

        if self.phase == LANDED:
            if t - self.phase_t0 > 2.0:
                self.done = True
            return self._coast(UP)

        return self._coast(UP)

    def _landing_burn(self, t, s):
        c = self.cfg
        h = self.height(s)
        tilt_now = math.acos(max(-1.0, min(1.0, float(s.rotation[2, 2]))))
        if h - c.foot_radius_m * math.sin(tilt_now) <= c.contact_height_m:     # lowest foot down
            self._touchdown(t, s)
            return self._coast(UP)
        if s.velocity[2] > 0.5 and h > 5.0:
            # climbing in a landing burn: coast back down and re-arm (ground guard re-ignites)
            self._set_phase(t, DESCENT, f"climbing during the landing burn at h {h:.1f} m; engine cut")
            return self._coast(UP)
        if laws.soft_cutoff(s, c.touchdown_speed, c.soft_drop_speed, c.gravity):
            return self._coast(UP)
        # the vehicle turns its thrust axis in seconds (gimbal-limited), so steer on the horizontal
        # velocity it will have once a new command has taken effect: v + a_thrust,h * lead
        m, _ = v.mass_properties(s.lox_kg, s.rp1_kg, s.rcs_gas_kg)
        a_thr = float(s.center_thrust_n) / m * np.asarray(s.rotation[:, 2], float)
        vh_true = float(np.linalg.norm(np.asarray(s.velocity[:2], float)))
        vel = np.asarray(s.velocity, float).copy()
        vel[:2] += a_thr[:2] * c.attitude_lead_s
        s = copy.copy(s)
        s.velocity = vel
        speed = float(np.linalg.norm(vel))
        if speed > c.retro_speed:
            # fast: gravity-turn braking straight against the velocity, the burn the boostback
            # aimed with (predict_impact_xy); engine-first is aerodynamically stable only there
            # no more tilt than the remaining horizontal speed needs: near zero the retrograde
            # direction swings across faster than the vehicle can follow
            tilt = math.radians(min(c.landing_max_tilt_deg, c.retro_tilt_per_mps * vh_true))
            d = _limit_tilt(-vel, tilt)
            f = d * min((float(laws.landing_burn_force(s, np.zeros(2), c.touchdown_speed, tilt, c.gravity)[2])
                         / max(float(d[2]), 0.3)), laws.thrust_limits(s, c.msl_origin_m)[1])
            self._f_dir, self._f_t = d, t
            return self._thrust(f, tilt)
        tilt = math.radians(15.0)
        f = laws.landing_burn_force(s, np.zeros(2), c.touchdown_speed, tilt, c.gravity, tau_v=c.landing_tau_v_s)
        d = self._rate_limit(_limit_tilt(_unit(f), tilt), t, c.boostback_rate_deg_s)
        f = d * min(float(f[2]) / max(float(d[2]), 0.3), laws.thrust_limits(s, c.msl_origin_m)[1])
        return self._thrust(f, tilt)

    def _touchdown(self, t, s):
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(s.rotation[2, 2])))))
        offset = float(np.linalg.norm(s.position[:2]))
        speed = float(np.linalg.norm(s.velocity))
        reached = self._target_miss <= self.cfg.tolerance_m
        c = self.cfg
        safe = (abs(float(s.velocity[2])) < c.safe_vertical_mps and float(np.linalg.norm(s.velocity[:2])) < c.safe_lateral_mps
                and tilt < c.safe_tilt_deg)
        self.result = {
            "success": bool(reached and safe and offset < c.pad_accuracy_m and not self.aborting),
            "target_reached": bool(reached),
            "target_miss_m": float(self._target_miss),
            "landing_error_m": offset,
            "touchdown_speed_mps": speed,
            "touchdown_tilt_deg": tilt,
            "propellant_left_kg": float(s.lox_kg + s.rp1_kg),
            "apex_m": float(self._apex),
            "aborted": self.aborting,
            "message": self.abort_reason if self.aborting else ("landed" if safe else "hard landing"),
        }
        self._set_phase(t, LANDED, f"touchdown {s.velocity[2]:.2f} m/s, lateral {np.linalg.norm(s.velocity[:2]):.2f} "
                                   f"m/s, tilt {tilt:.1f} deg, {offset:.1f} m from the pad centre")
