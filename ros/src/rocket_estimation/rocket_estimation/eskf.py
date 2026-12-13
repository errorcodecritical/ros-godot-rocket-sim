"""Error-state Kalman filter for the vehicle state (ROS-free).

Navigation point: the IMU (imu_a_link, axes parallel to base_link). Nominal state
    p   IMU position in map ENU [m]          v   its velocity [m/s]
    R   base_link -> map rotation            b_a accelerometer bias [m/s^2]
    b_g gyro bias [rad/s]                     b_h barometric height bias [m]
    b_n GNSS position bias of receiver n (first-order Gauss-Markov, as Godot models it)
and a 22-dim error state (dp, dv, dtheta, db_a, db_g, db_h, db_1, db_2) with dtheta a local
(body-frame) rotation: R_true = R Exp(dtheta) (Sola, "Quaternion kinematics for the
error-state Kalman filter", 2017).

Propagation follows how Godot's IMUSensorROS samples (rate = rotation over the tick,
specific force = mean over the sample in the sensor frame at its end) and how Godot
integrates (semi-implicit Euler at physics_dt, several ticks per IMU sample); gravity is
Godot's (0, 0, -9.8). Updates (each with a chi-square gate):
    GNSS position at an antenna         p + R l + b_n   (the bias states keep a slowly
                                        drifting fix from being read as attitude through the
                                        14 m lever arm)
    GNSS velocity at an antenna         v + R (w x (l - l_imu))
    barometric height of the port       z + (R l)_z + b_h (pressure through the ISA)
    range to the pad plane              (z of the sensor) / (-beam_z), only where the beam
                                        meets the pad (its height is the one known)
    pad-marker position of base_link    p - R l_imu   (rocket_perception.pad_pose)
All lever arms l are base_link coordinates from the URDF, taken relative to the IMU here.
"""

import math
from dataclasses import dataclass

import numpy as np

GRAVITY = np.array([0.0, 0.0, -9.8])
PAD_RADIUS_M = 43.0


def skew(a):
    return np.array([[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]])


def so3_exp(phi):
    ang = float(np.linalg.norm(phi))
    if ang < 1e-9:
        return np.eye(3) + skew(phi)
    k = skew(phi / ang)
    return np.eye(3) + math.sin(ang) * k + (1.0 - math.cos(ang)) * k @ k


def isa_height(pressure_pa):
    """Height above mean sea level of a pressure in the ISA troposphere."""
    return 288.15 / 0.0065 * (1.0 - (pressure_pa / 101325.0) ** (287.053 * 0.0065 / 9.80665))


@dataclass
class EskfConfig:
    # IMU noise densities and bias random walks (continuous-time); the scene's IMUs may be
    # configured noise-free, these keep the filter honest about real hardware
    accel_noise: float = 0.05           # [m/s^2 / sqrt(Hz)]
    gyro_noise: float = 0.001           # [rad/s / sqrt(Hz)]
    accel_bias_walk: float = 0.0005     # [m/s^2 / sqrt(s)]
    gyro_bias_walk: float = 5e-6        # [rad/s / sqrt(s)]
    baro_bias_walk: float = 0.02        # [m / sqrt(s)]
    # measurement noise (1 sigma); GNSS includes its slowly varying bias
    gnss_horizontal_m: float = 0.8      # white part
    gnss_vertical_m: float = 1.5
    gnss_bias_m: float = 0.5            # Gauss-Markov bias, per axis
    gnss_bias_tau_s: float = 120.0
    gnss_velocity_mps: float = 0.08
    baro_m: float = 0.25
    range_m: float = 0.05
    range_fraction: float = 0.002
    gate_chi2: float = 25.0             # innovations beyond this (Mahalanobis^2) are rejected
    msl_origin_m: float = 3.0           # height of the map origin (pad surface) above MSL
    physics_dt: float = 1.0 / 300.0     # Godot physics tick (project physics_ticks_per_second)
    # initial uncertainty
    init_pos_m: float = 2.0
    init_vel_mps: float = 0.1
    init_att_rad: float = math.radians(0.1)   # pad alignment (known launch attitude)
    init_accel_bias: float = 0.02
    init_gyro_bias: float = 2e-4
    init_baro_bias_m: float = 5.0


class Eskf:
    N = 22
    BIAS = {0: slice(16, 19), 1: slice(19, 22)}      # GNSS receiver -> its bias states

    def __init__(self, cfg=None, imu_lever=(0.0, 0.0, -3.0)):
        self.cfg = cfg or EskfConfig()
        self.l_imu = np.asarray(imu_lever, float)          # IMU in base_link
        self.p = np.zeros(3)
        self.v = np.zeros(3)
        self.R = np.eye(3)
        self.b_a = np.zeros(3)
        self.b_g = np.zeros(3)
        self.b_h = 0.0
        self.b_n = np.zeros(6)
        self.P = np.eye(self.N)
        self.t = None
        self.w = np.zeros(3)                                # last bias-corrected body rate
        self.acc = np.zeros(3)                              # last acceleration of the IMU point (map)
        self.initialized = False
        self.stats = {"gnss_pos": [0, 0], "gnss_vel": [0, 0], "baro": [0, 0], "range": [0, 0], "pad": [0, 0]}

    # ------------------------------------------------------------------ setup
    def initialize(self, t, R_body_to_map, p_base, v_base=(0.0, 0.0, 0.0), baro_bias=0.0):
        c = self.cfg
        self.R = np.asarray(R_body_to_map, float).copy()
        self.p = np.asarray(p_base, float) + self.R @ self.l_imu
        self.v = np.asarray(v_base, float).copy()
        self.b_h = float(baro_bias)
        self.P = np.diag([c.init_pos_m ** 2] * 3 + [c.init_vel_mps ** 2] * 3 + [c.init_att_rad ** 2] * 3
                         + [c.init_accel_bias ** 2] * 3 + [c.init_gyro_bias ** 2] * 3 + [c.init_baro_bias_m ** 2]
                         + [c.gnss_bias_m ** 2] * 6)
        self.t = t
        self.initialized = True

    # ------------------------------------------------------------------ propagation
    def predict(self, t, gyro, accel):
        """IMU sample at time t: body rate [rad/s] and specific force [m/s^2] (IMU axes = body)."""
        if not self.initialized:
            return
        dt = t - self.t
        self.t = t
        if dt <= 0.0 or dt > 0.5:
            return
        c = self.cfg
        a = np.asarray(accel, float) - self.b_a
        w = np.asarray(gyro, float) - self.b_g
        self.w = w
        # Godot's IMU: the rate is the rotation over the tick, the specific force the velocity
        # change over the tick expressed in the sensor frame at its end; the body then moves
        # semi-implicitly (position with the new velocity)
        self.R = self.R @ so3_exp(w * dt)
        u, _, vt = np.linalg.svd(self.R)
        self.R = u @ vt
        R_old = self.R
        acc = self.R @ a + GRAVITY
        # n semi-implicit physics sub-steps per IMU sample move the body by
        # v dt + (1 + 1/n) a dt^2 / 2
        n = max(1, round(dt / c.physics_dt))
        self.p = self.p + self.v * dt + 0.5 * (1.0 + 1.0 / n) * acc * dt * dt
        self.v = self.v + acc * dt
        self.acc = acc
        F = np.eye(self.N)
        F[0:3, 3:6] = np.eye(3) * dt
        F[3:6, 6:9] = -R_old @ skew(a) * dt
        F[3:6, 9:12] = -R_old * dt
        F[6:9, 6:9] = so3_exp(-w * dt)
        F[6:9, 12:15] = -np.eye(3) * dt
        decay = math.exp(-dt / c.gnss_bias_tau_s)
        F[16:22, 16:22] = np.eye(6) * decay
        q = np.zeros(self.N)
        q[16:22] = c.gnss_bias_m ** 2 * (1.0 - decay * decay)
        q[3:6] = c.accel_noise ** 2 * dt
        q[6:9] = c.gyro_noise ** 2 * dt
        q[9:12] = c.accel_bias_walk ** 2 * dt
        q[12:15] = c.gyro_bias_walk ** 2 * dt
        q[15] = c.baro_bias_walk ** 2 * dt
        self.P = F @ self.P @ F.T + np.diag(q)

    # ------------------------------------------------------------------ updates
    def _at(self, t):
        """(p, v, R) extrapolated from the last IMU sample to time t: the other sensors
        sample between IMU samples, and an update applied to a state up to one IMU period
        old would shift the estimate by velocity (and acceleration) times that age."""
        if t is None or self.t is None:
            return self.p, self.v, self.R
        dt = float(np.clip(t - self.t, -0.05, 0.05))
        return (self.p + self.v * dt + 0.5 * self.acc * dt * dt, self.v + self.acc * dt,
                self.R @ so3_exp(self.w * dt))

    def _update(self, kind, y, H, Rm):
        S = H @ self.P @ H.T + Rm
        Si = np.linalg.inv(S)
        d2 = float(y @ Si @ y)
        self.stats[kind][1] += 1
        if d2 > self.cfg.gate_chi2:
            return False
        self.stats[kind][0] += 1
        K = self.P @ H.T @ Si
        dx = K @ y
        self.p = self.p + dx[0:3]
        self.v = self.v + dx[3:6]
        self.R = self.R @ so3_exp(dx[6:9])
        self.b_a = self.b_a + dx[9:12]
        self.b_g = self.b_g + dx[12:15]
        self.b_h = self.b_h + dx[15]
        self.b_n = self.b_n + dx[16:22]
        I_KH = np.eye(self.N) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ Rm @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        return True

    def update_gnss_position(self, enu, antenna_lever, receiver=0, t=None):
        """Antenna position in map ENU [m] at time t; antenna_lever in base_link; receiver 0 or 1."""
        if not self.initialized:
            return False
        c = self.cfg
        p, _, R = self._at(t)
        l = np.asarray(antenna_lever, float) - self.l_imu
        b = self.BIAS[receiver]
        h = p + R @ l + self.b_n[b.start - 16:b.stop - 16]
        H = np.zeros((3, self.N))
        H[:, 0:3] = np.eye(3)
        H[:, 6:9] = -self.R @ skew(l)
        H[:, b] = np.eye(3)
        Rm = np.diag([c.gnss_horizontal_m ** 2] * 2 + [c.gnss_vertical_m ** 2])
        return self._update("gnss_pos", np.asarray(enu, float) - h, H, Rm)

    def update_gnss_velocity(self, v_enu, antenna_lever, t=None):
        if not self.initialized:
            return False
        c = self.cfg
        _, v, R = self._at(t)
        l = np.asarray(antenna_lever, float) - self.l_imu
        h = v + R @ np.cross(self.w, l)
        H = np.zeros((3, self.N))
        H[:, 3:6] = np.eye(3)
        H[:, 6:9] = -self.R @ skew(np.cross(self.w, l))
        H[:, 12:15] = self.R @ skew(l)
        Rm = np.eye(3) * c.gnss_velocity_mps ** 2
        return self._update("gnss_vel", np.asarray(v_enu, float) - h, H, Rm)

    def update_baro(self, pressure_pa, port_lever, t=None):
        if not self.initialized:
            return False
        c = self.cfg
        p, _, R = self._at(t)
        l = np.asarray(port_lever, float) - self.l_imu
        h_meas = isa_height(pressure_pa) - c.msl_origin_m            # height above the map origin
        h_pred = p[2] + (R @ l)[2] + self.b_h
        H = np.zeros((1, self.N))
        H[0, 2] = 1.0
        H[0, 6:9] = (-self.R @ skew(l))[2]
        H[0, 15] = 1.0
        return self._update("baro", np.array([h_meas - h_pred]), H, np.array([[c.baro_m ** 2]]))

    def update_pad_position(self, p_base, sigma_m, t=None):
        """base_link position in map from the pad markers (rocket_perception.pad_pose): referenced
        to the pad itself, so it also pins down the GNSS biases."""
        if not self.initialized:
            return False
        pt, _, R = self._at(t)
        l = -self.l_imu                                   # base_link relative to the IMU
        H = np.zeros((3, self.N))
        H[:, 0:3] = np.eye(3)
        H[:, 6:9] = -R @ skew(l)
        return self._update("pad", np.asarray(p_base, float) - (pt + R @ l), H, np.eye(3) * sigma_m ** 2)

    def predict_range(self, sensor_lever, beam_body, p=None, R=None):
        """Predicted range to the pad plane, or None if the beam does not meet the pad."""
        p = self.p if p is None else p
        R = self.R if R is None else R
        s = p + R @ (np.asarray(sensor_lever, float) - self.l_imu)
        d = R @ np.asarray(beam_body, float)
        if -d[2] < 0.5 or s[2] <= 0.0:
            return None
        r = s[2] / -d[2]
        foot = s[:2] + d[:2] * r
        if math.hypot(*foot) > PAD_RADIUS_M - 3.0:
            return None
        return r

    def update_range(self, rng, sensor_lever, beam_body, max_range=None, sigma_m=None, sigma_fraction=None,
                     t=None):
        if not self.initialized or not np.isfinite(rng):
            return False
        c = self.cfg
        p_t, _, R_t = self._at(t)
        r0 = self.predict_range(sensor_lever, beam_body, p=p_t, R=R_t)
        if r0 is None or (max_range is not None and r0 > max_range):
            return False
        H = np.zeros((1, self.N))
        eps = 1e-4
        for i in range(3):
            dp = np.zeros(3)
            dp[i] = eps
            r1 = self.predict_range(sensor_lever, beam_body, p=p_t + dp, R=R_t)
            H[0, i] = 0.0 if r1 is None else (r1 - r0) / eps
            r1 = self.predict_range(sensor_lever, beam_body, p=p_t, R=R_t @ so3_exp(dp))
            H[0, 6 + i] = 0.0 if r1 is None else (r1 - r0) / eps
        sigma = ((c.range_m if sigma_m is None else sigma_m)
                 + (c.range_fraction if sigma_fraction is None else sigma_fraction) * r0)
        return self._update("range", np.array([rng - r0]), H, np.array([[sigma ** 2]]))

    # ------------------------------------------------------------------ output
    def base_state(self):
        """(position, velocity in map, rotation, body rate) of base_link."""
        lever = self.R @ self.l_imu
        p = self.p - lever
        v = self.v - self.R @ np.cross(self.w, self.l_imu)
        return p, v, self.R.copy(), self.w.copy()

    def sigmas(self):
        d = np.sqrt(np.maximum(np.diag(self.P), 0.0))
        return {"pos": d[0:3], "vel": d[3:6], "att": d[6:9], "accel_bias": d[9:12],
                "gyro_bias": d[12:15], "baro_bias": d[15], "gnss_bias": d[16:22]}
