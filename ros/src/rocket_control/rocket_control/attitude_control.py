"""Attitude and thrust control: a guidance command + vehicle state -> actuator set-points.

Pure Python (no ROS) so the same code flies in closed-loop tests; controller_node.py is
the ROS wrapper.

Thrust mode: the thrust axis (base_link +z) is pointed along the commanded specific force
(tilt-limited), roll holds the commanded heading. Pitch/yaw torque comes from the centre
engine gimbal while it produces thrust, with the RCS covering what exceeds the gimbal's
authority; roll always uses the RCS roll pairs. Throttle = m |f| / (n cos e) corrected for
the ambient-pressure loss, where e is the pointing error (capped).
Coast mode: RCS only, with an attitude/rate deadband to save gas.
Drift mode: engines off, no attitude target; the RCS only brakes body rates above
drift_rate_limit (engine-first descent is aerodynamically stable on its own).
Grid fins (every mode, once there is airflow): they take the torque demand first, since
their authority costs no gas; gimbal and RCS cover the rest. In drift mode the fins damp
all body rates. Fin torque per unit deflection ~ dynamic pressure x cos(angle of the
airflow from the tail): the fins sit at the top, so they steer most engine-first and
reverse when flying nose-first. Engine-first (airflow towards +z body):
  grid_fin px > 0: torque_x < 0, nx > 0: torque_x > 0, py > 0: torque_y < 0,
  ny > 0: torque_y > 0; all four > 0: torque_z > 0 (about a fifth as strong).

Torque conventions (base_link, derived from the URDF geometry):
  gimbal_x > 0 tilts the thrust axis towards -y: torque_x = -T L sin(gimbal_x)
  gimbal_y > 0 (URDF axis -y) tilts it towards -x: torque_y = +T L sin(gimbal_y)
  with L = z_com - z_thrust_point > 0.
  pitchyaw_py (+x torque), _ny (-x), _nx (+y), _px (-y); roll_ccw (+z), roll_cw (-z).
"""

import math
from dataclasses import dataclass, field

import numpy as np

from rocket_common import vehicle as v

UP = np.array([0.0, 0.0, 1.0])
RCS_INDEX = {name: i for i, name in enumerate(v.RCS)}


@dataclass
class VehicleState:
    position: np.ndarray            # base_link origin in map (ENU) [m]
    rotation: np.ndarray            # 3x3, base_link -> map
    velocity: np.ndarray            # map frame [m/s]
    rates: np.ndarray               # body rates, base_link [rad/s]
    lox_kg: float = 4917.0
    rp1_kg: float = 2083.0
    rcs_gas_kg: float = v.RCS_GAS_DEFAULT_KG
    legs_deployed: bool = True      # ActuatorState: every leg fully deployed
    center_thrust_n: float = 0.0    # measured thrust of the centre engine


@dataclass
class GuidanceSetpoint:
    mode: int = 0                   # 0 coast, 1 thrust, 2 drift (rocket_interfaces/GuidanceCommand)
    engine_mask: int = 1
    specific_force: np.ndarray = field(default_factory=lambda: np.zeros(3))
    attitude: np.ndarray | None = None    # 3x3 base_link -> map target (None: upright, current heading)
    max_tilt_rad: float = 0.0
    legs_deploy: bool = False


@dataclass
class Gains:
    pitch_omega: float = 1.2        # closed-loop natural frequency, pitch/yaw [rad/s]
    pitch_zeta: float = 0.9
    roll_omega: float = 1.0
    roll_zeta: float = 0.9
    max_tilt_rad: float = math.radians(20.0)
    max_pointing_error_rad: float = math.radians(30.0)   # cap of the 1/cos throttle correction
    coast_deadband_rad: float = math.radians(0.5)
    coast_rate_deadband: float = 0.01
    drift_rate_limit: float = 0.30  # [rad/s] drift mode brakes body rates above this
    fin_pitch_gain: float = 39.6    # [N m / (rad Pa)] one fin, engine-first (fitted to the Godot fin model)
    fin_roll_gain: float = 7.3      # [N m / (rad Pa)] one fin, roll
    fin_min_speed: float = 8.0      # [m/s] below this the fins are left alone
    rcs_assist_error_rad: float = math.radians(5.0)   # thrusting: RCS helps a saturated gimbal
                                                      # only beyond this pointing error (gas)
    thrust_efficiency_gain: float = 0.01    # per control step (100 Hz: ~1 s time constant)
    thrust_efficiency_forget_steps: int = 2000   # engine off this long (20 s at 100 Hz): forget it
    rcs_min_duty: float = 0.05      # below this the PWM's minimum impulse bit drops it anyway


def rotvec_from_matrix(r):
    """Rotation vector (axis * angle) of a rotation matrix."""
    c = max(-1.0, min(1.0, (np.trace(r) - 1.0) / 2.0))
    angle = math.acos(c)
    w = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    if angle < 1e-7:
        return 0.5 * w
    if math.pi - angle < 1e-4:   # ~180 deg: axis from the symmetric part
        d = np.sqrt(np.maximum((np.diag(r) + 1.0) / 2.0, 0.0))
        i = int(np.argmax(d))
        axis = np.array(r[:, i] + np.eye(3)[:, i]) / max(2.0 * d[i], 1e-9)
        return axis / np.linalg.norm(axis) * angle
    return w * (angle / (2.0 * math.sin(angle)))


def limit_tilt(direction, max_tilt):
    """Rotate a unit vector towards UP so it is at most max_tilt from vertical."""
    tilt = math.acos(max(-1.0, min(1.0, float(direction @ UP))))
    if tilt <= max_tilt:
        return direction
    horiz = direction - UP * (direction @ UP)
    n = np.linalg.norm(horiz)
    horiz = horiz / n if n > 1e-9 else np.array([1.0, 0.0, 0.0])
    return UP * math.cos(max_tilt) + horiz * math.sin(max_tilt)


def target_rotation(z_axis, heading_x):
    """Rotation with the given body z, body x as close as possible to heading_x."""
    y = np.cross(z_axis, heading_x)
    n = np.linalg.norm(y)
    if n < 1e-6:
        y = np.cross(z_axis, np.array([1.0, 0.0, 0.0]) if abs(z_axis[0]) < 0.9 else np.array([0.0, 1.0, 0.0]))
        n = np.linalg.norm(y)
    y = y / n
    x = np.cross(y, z_axis)
    return np.column_stack([x, y, z_axis])


class AttitudeController:
    def __init__(self, gains=None, msl_origin_m=3.0):
        self.g = gains or Gains()
        self.msl_origin_m = msl_origin_m
        self.diagnostics = {}
        # thrust efficiency: measured / modelled centre-engine thrust, learned while the engine
        # runs steadily, so a weaker or stronger engine than the model still gets the specific
        # force guidance asks for (the guidance laws are open-loop in thrust)
        self.thrust_efficiency = 1.0
        self._last_throttle = None
        self._idle_steps = 0

    def _fins(self, s, r, demand):
        """Grid-fin deflections (vehicle.GRID_FINS order) for a body torque demand, and the
        torque they are expected to give."""
        g = self.g
        air = r.T @ (-np.asarray(s.velocity, float))         # relative airflow, body axes (no wind estimate)
        speed = float(np.linalg.norm(air))
        fins = np.zeros(len(v.GRID_FINS))
        if speed < g.fin_min_speed:
            return fins, np.zeros(3)
        alt = self.msl_origin_m + float(s.position[2])
        rho = v.ambient_pressure(alt) / (287.053 * (288.15 - 0.0065 * max(alt, 0.0)))
        q = 0.5 * rho * speed * speed
        tail = air[2] / speed                                  # +1 engine-first, -1 nose-first
        gp, gr = g.fin_pitch_gain * q * tail, g.fin_roll_gain * q * tail
        if abs(gp) < 100.0:
            return fins, np.zeros(3)
        dx, dy = demand[0] / (2.0 * gp), demand[1] / (2.0 * gp)
        dr = demand[2] / (4.0 * gr)
        lim = v.GRID_FIN_LIMIT_RAD
        px, py, nx, ny = (np.clip(-dx + dr, -lim, lim), np.clip(-dy + dr, -lim, lim),
                          np.clip(dx + dr, -lim, lim), np.clip(dy + dr, -lim, lim))
        fins[:] = (px, py, nx, ny)
        produced = np.array([gp * (nx - px), gp * (ny - py), gr * (px + py + nx + ny)])
        return fins, produced

    def step(self, s: VehicleState, cmd: GuidanceSetpoint):
        """Returns a dict with ActuatorCommand fields (lists in rocket_common.vehicle order)."""
        g = self.g
        mass, com_z = v.mass_properties(s.lox_kg, s.rp1_kg, s.rcs_gas_kg)
        i_lat, i_roll = v.inertia_estimate(mass)
        r = s.rotation
        thrusting = cmd.mode == 1 and cmd.engine_mask != 0

        # --- desired attitude
        heading = cmd.attitude[:, 0] if cmd.attitude is not None else r[:, 0]
        if thrusting:
            f = np.asarray(cmd.specific_force, float)
            fn = float(np.linalg.norm(f))
            z_des = f / fn if fn > 1e-3 else UP
            z_des = limit_tilt(z_des, cmd.max_tilt_rad or g.max_tilt_rad)
        else:
            fn = 0.0
            z_des = cmd.attitude[:, 2] if cmd.attitude is not None else UP
        r_des = target_rotation(z_des, heading)
        err = rotvec_from_matrix(r.T @ r_des)               # body frame
        w = np.asarray(s.rates, float)

        # --- PD torque demand
        kp = np.array([g.pitch_omega ** 2, g.pitch_omega ** 2, g.roll_omega ** 2])
        kd = np.array([2 * g.pitch_zeta * g.pitch_omega, 2 * g.pitch_zeta * g.pitch_omega,
                       2 * g.roll_zeta * g.roll_omega])
        inertia = np.array([i_lat, i_lat, i_roll])
        torque = inertia * (kp * err - kd * w)
        if not thrusting and np.linalg.norm(err) < g.coast_deadband_rad and np.linalg.norm(w) < g.coast_rate_deadband:
            torque[:] = 0.0
        if cmd.mode == 2:                                   # drift: brake excess rates only
            excess = np.sign(w) * np.maximum(np.abs(w) - g.drift_rate_limit, 0.0)
            torque = -inertia * kd * excess * 4.0

        # --- grid fins first: free torque from the airflow
        fin_demand = -inertia * kd * w if cmd.mode == 2 else inertia * (kp * err - kd * w)
        fins, fin_torque = self._fins(s, r, fin_demand)
        # what the fins deliver comes off the demand, never past zero (no RCS fighting the fins)
        torque = torque - np.where(torque * fin_torque > 0.0,
                                   np.sign(torque) * np.minimum(np.abs(torque), np.abs(fin_torque)), 0.0)

        # --- gimbal (centre engine) for pitch/yaw while it produces thrust
        gimbal = np.zeros(2)
        lever = com_z - v.CENTER_THRUST_POINT_Z
        t_c = s.center_thrust_n
        residual = torque.copy()
        if thrusting and (cmd.engine_mask & 1) and t_c > 1000.0:
            smax = math.sin(v.GIMBAL_LIMIT_RAD)
            sx = max(-smax, min(smax, -torque[0] / (t_c * lever)))
            sy = max(-smax, min(smax, torque[1] / (t_c * lever)))
            gimbal = np.array([math.asin(sx), math.asin(sy)])
            residual[0] = torque[0] + t_c * lever * sx
            residual[1] = torque[1] - t_c * lever * sy
            if math.hypot(err[0], err[1]) < g.rcs_assist_error_rad:
                residual[0] = residual[1] = 0.0

        # --- RCS for the residual (all of it when coasting)
        rcs = [0.0] * len(v.RCS)
        pitch_lever = v.RCS_PITCHYAW_Z - com_z
        roll_torque = 2.0 * v.RCS_THRUST_N * v.RCS_RADIUS_M

        def fire(name, duty):
            if duty >= g.rcs_min_duty:
                rcs[RCS_INDEX[name]] = min(duty, 1.0)

        fire("pitchyaw_py" if residual[0] > 0 else "pitchyaw_ny", abs(residual[0]) / (v.RCS_THRUST_N * pitch_lever))
        fire("pitchyaw_nx" if residual[1] > 0 else "pitchyaw_px", abs(residual[1]) / (v.RCS_THRUST_N * pitch_lever))
        for side in ("a", "b"):
            fire(f"roll_ccw_{side}" if residual[2] > 0 else f"roll_cw_{side}", abs(residual[2]) / roll_torque)

        # --- throttle
        throttle = [0.0] * len(v.ENGINES)
        saturated = ""
        if thrusting:
            n = bin(cmd.engine_mask & 0b11111).count("1")
            pointing = math.acos(max(-1.0, min(1.0, float(r[:, 2] @ z_des))))
            align = math.cos(min(pointing, g.max_pointing_error_rad))
            p_amb = v.ambient_pressure(self.msl_origin_m + float(s.position[2]))
            if self._last_throttle is not None and s.center_thrust_n > 1000.0:
                model = v.engine_thrust(self._last_throttle, p_amb)
                ratio = s.center_thrust_n / model if model > 0.0 else 1.0
                if 0.85 < ratio < 1.15:                     # steady running (not start-up or shutdown)
                    self.thrust_efficiency += g.thrust_efficiency_gain * (ratio - self.thrust_efficiency)
            thr = v.throttle_for_thrust(mass * fn / (n * align * self.thrust_efficiency), p_amb)
            if thr < v.MIN_THROTTLE:
                saturated = "low"
            elif thr > 1.0:
                saturated = "high"
            thr = min(max(thr, v.MIN_THROTTLE), 1.0)
            self._last_throttle = thr
            for i in range(len(v.ENGINES)):
                if cmd.engine_mask & (1 << i):
                    throttle[i] = thr

        if not thrusting:
            self._last_throttle = None
            self._idle_steps += 1
            if self._idle_steps > g.thrust_efficiency_forget_steps:   # a new flight: learn afresh
                self.thrust_efficiency = 1.0
        else:
            self._idle_steps = 0
        self.diagnostics = {"fin_torque": fin_torque, "mass": mass, "com_z": com_z, "attitude_error_deg": math.degrees(np.linalg.norm(err)),
                            "torque": torque, "throttle_saturation": saturated, "thrust_demand_n": mass * fn}
        return {"engine_throttle": throttle, "gimbal_x": float(gimbal[0]), "gimbal_y": float(gimbal[1]),
                "grid_fin": [float(q) for q in fins], "rcs": rcs, "legs_deploy": bool(cmd.legs_deploy)}


def rotation_from_quaternion(x, y, z, w):
    """3x3 rotation matrix of a (normalised) quaternion."""
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def quaternion_from_rotation(r):
    """(x, y, z, w) of a rotation matrix."""
    t = np.trace(r)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return ((r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s, 0.25 * s)
    i = int(np.argmax(np.diag(r)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + r[i, i] - r[j, j] - r[k, k]) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (r[j, i] + r[i, j]) / s
    q[k] = (r[k, i] + r[i, k]) / s
    q[3] = (r[k, j] - r[j, k]) / s
    return tuple(q)


def state_from_messages(odom, actuator_state=None):
    """VehicleState from nav_msgs/Odometry (+ rocket_interfaces/ActuatorState)."""
    p, q, t = odom.pose.pose.position, odom.pose.pose.orientation, odom.twist.twist
    r = rotation_from_quaternion(q.x, q.y, q.z, q.w)
    s = VehicleState(position=np.array([p.x, p.y, p.z]), rotation=r,
                     velocity=r @ np.array([t.linear.x, t.linear.y, t.linear.z]),
                     rates=np.array([t.angular.x, t.angular.y, t.angular.z]))
    if actuator_state is not None:
        s.lox_kg, s.rp1_kg, s.rcs_gas_kg = actuator_state.lox_kg, actuator_state.rp1_kg, actuator_state.rcs_gas_kg
        s.center_thrust_n = float(actuator_state.engine_thrust_n[0])
        s.legs_deployed = bool(actuator_state.legs_deployed)
    return s
