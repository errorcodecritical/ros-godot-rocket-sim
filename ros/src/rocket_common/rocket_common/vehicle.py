"""Actuator layout shared by the bridge, tools and (later) the controller.

The order matches the arrays of rocket_interfaces/ActuatorCommand and ActuatorState,
and the names are the URDF's. The Godot side (rocket/rocket_actuators.gd) maps the
same names to its scene nodes, so a channel sample carries `<field>/<name>` labels and
both ends agree by name, not by position.
"""

ENGINES = ("center", "outer_px", "outer_nx", "outer_py", "outer_ny")
GRID_FINS = ("px", "py", "nx", "ny")
RCS = ("pitchyaw_px", "pitchyaw_py", "pitchyaw_nx", "pitchyaw_ny",
       "roll_cw_a", "roll_cw_b", "roll_ccw_a", "roll_ccw_b")
LEGS = ("leg_1", "leg_2", "leg_3", "leg_4")

# URDF revolute joints driven by the actuators, in /joint_states order.
JOINTS = (("engine_center_gimbal_x_joint", "engine_center_gimbal_y_joint")
          + tuple(f"grid_fin_{f}_joint" for f in GRID_FINS)
          + tuple(f"{leg}_hinge_joint" for leg in LEGS))

# Channel value names, in the order the bridge writes ActuatorCommand values.
COMMAND_NAMES = (tuple(f"engine_throttle/{e}" for e in ENGINES)
                 + ("gimbal_x", "gimbal_y")
                 + tuple(f"grid_fin/{f}" for f in GRID_FINS)
                 + tuple(f"rcs/{r}" for r in RCS)
                 + ("legs_deploy",))

# Channel value names of the "actuator_state" schema written by Godot.
STATE_NAMES = (tuple(f"engine_state/{e}" for e in ENGINES)
               + tuple(f"engine_throttle/{e}" for e in ENGINES)
               + tuple(f"engine_thrust_n/{e}" for e in ENGINES)
               + tuple(f"engine_ignitions_left/{e}" for e in ENGINES)
               + tuple(f"rcs_duty/{r}" for r in RCS)
               + ("legs_deployed", "lox_kg", "rp1_kg", "rcs_gas_kg", "command_age_s", "command_timed_out"))


# ---------------------------------------------------------------------------------------
# Physical model: a mirror of rocket/rocket_physics.gd and rocket_lander.tscn defaults
# (keep in sync). Lengths are base_link z (= Godot body y): +z nose, origin mid-fuselage.
# The flight software uses these as its *nominal* vehicle model; the simulation is truth.
# ---------------------------------------------------------------------------------------
G0 = 9.80665
THRUST_VAC_N = 934000.0          # per engine
EXIT_AREA_M2 = 0.88
ISP_VAC_S = 311.0
MIN_THROTTLE = 0.4
MIXTURE_RATIO = 2.36             # LOX / RP-1

DRY_MASS_KG = 18000.0
DRY_COM_Z = -5.0
LOX_TANK_Z = (0.0, 9.0)          # bottom, top
RP1_TANK_Z = (-9.0, 0.0)
LOX_CAPACITY_KG = 5000.0
RP1_CAPACITY_KG = 2000.0
LOX_DEFAULT_KG = 4917.0
RP1_DEFAULT_KG = 2083.0
RCS_GAS_COM_Z = 9.0
RCS_GAS_DEFAULT_KG = 150.0       # rocket_physics.gd rcs_gas_kg

# Vehicle loss. The Monte Carlo (rocket_guidance/test/montecarlo.py) classifies a touchdown
# beyond any of these as "vehicle lost". In Godot, rocket/rocket_failure.gd explodes the
# vehicle on CRASH_VERTICAL_MPS (hard_landing_mps; keep in sync); tip-overs there come from
# the contact physics (body shape on the ground).
CRASH_VERTICAL_MPS = 6.0         # foot contact faster than this: legs fail
CRASH_LATERAL_MPS = 4.0          # sliding faster than this on touchdown tips the vehicle over
CRASH_TILT_DEG = 15.0            # touchdown tilt beyond this tips the vehicle over
PAD_RADIUS_M = 43.0              # LZ-1-sized pad; beyond it the feet land on rough ground

GIMBAL_PIVOT_Z = -11.4
CENTER_THRUST_POINT_Z = -11.7
GIMBAL_LIMIT_RAD = 0.0873
GRID_FIN_LIMIT_RAD = 0.5236       # rocket_actuators.gd grid_fin_*_joint limits
RCS_THRUST_N = 10000.0
RCS_PITCHYAW_Z = 9.6
RCS_RADIUS_M = 1.5
FEET_BOTTOM_Z = -13.49           # bottom of the foot pads (legs deployed)
BODY_RADIUS_M = 1.5
BODY_LENGTH_M = 28.0             # skirt to nose cap


def mass_properties(lox_kg, rp1_kg, rcs_gas_kg):
    """(mass, centre-of-mass z) as RocketPhysics._update_mass_properties computes them."""
    lox_f = min(max(lox_kg / LOX_CAPACITY_KG, 0.0), 1.0)
    rp1_f = min(max(rp1_kg / RP1_CAPACITY_KG, 0.0), 1.0)
    lox_c = LOX_TANK_Z[0] + 0.5 * lox_f * (LOX_TANK_Z[1] - LOX_TANK_Z[0])
    rp1_c = RP1_TANK_Z[0] + 0.5 * rp1_f * (RP1_TANK_Z[1] - RP1_TANK_Z[0])
    m = DRY_MASS_KG + lox_kg + rp1_kg + rcs_gas_kg
    com = (DRY_MASS_KG * DRY_COM_Z + lox_kg * lox_c + rp1_kg * rp1_c + rcs_gas_kg * RCS_GAS_COM_Z) / m
    return m, com


def inertia_estimate(mass):
    """(lateral, roll) moments of inertia [kg m^2] of a uniform cylinder of the body's size.

    Only an estimate (Godot derives the real inertia from the collision shapes); the
    attitude controller's gains carry the margin.
    """
    lateral = mass * (3 * BODY_RADIUS_M ** 2 + BODY_LENGTH_M ** 2) / 12.0
    roll = 0.5 * mass * BODY_RADIUS_M ** 2
    return lateral, roll


def ambient_pressure(msl_altitude_m):
    """ISA static pressure [Pa] (troposphere; the hop and landing stay well below 11 km)."""
    h = max(msl_altitude_m, 0.0)
    return 101325.0 * (1.0 - 0.0065 * h / 288.15) ** (G0 / (287.053 * 0.0065))


def engine_thrust(throttle, p_ambient):
    """Delivered thrust [N] of one engine: T_vac(throttle) - p_ambient * A_exit."""
    return max(throttle * THRUST_VAC_N - p_ambient * EXIT_AREA_M2, 0.0)


def throttle_for_thrust(thrust_n, p_ambient):
    """Throttle of one engine that delivers thrust_n (unclamped)."""
    return (thrust_n + p_ambient * EXIT_AREA_M2) / THRUST_VAC_N


def mass_flow(throttle):
    """Propellant mass flow [kg/s] of one engine."""
    return throttle * THRUST_VAC_N / (ISP_VAC_S * G0)

# Engine transients (mirror of rocket/rocket_actuators.gd defaults; keep in sync).
IGNITION_DELAY_S = 0.35
SPOOL_UP_S = 0.5
THROTTLE_RATE_PER_S = 0.6
SHUTDOWN_S = 0.25


def startup_throttle(t, target):
    """Throttle t seconds after an ignition command that then holds `target`."""
    if t < IGNITION_DELAY_S:
        return 0.0
    if t < IGNITION_DELAY_S + SPOOL_UP_S:
        return MIN_THROTTLE * (t - IGNITION_DELAY_S) / SPOOL_UP_S
    target = min(max(target, MIN_THROTTLE), 1.0)
    return min(target, MIN_THROTTLE + THROTTLE_RATE_PER_S * (t - IGNITION_DELAY_S - SPOOL_UP_S))
