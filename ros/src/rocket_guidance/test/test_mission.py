"""Mission guidance (rocket_guidance.mission) unit checks without ROS. Whole missions are
flown and judged in Godot (tests/flight/mission.json, `pixi run test-sim`)."""

import math

import numpy as np

from rocket_common.geo import LocalFrame
from rocket_control.attitude_control import VehicleState
from rocket_guidance.mission import (ASCENT, IDLE, MissionConfig, MissionGuidance, check_envelope,
                                     predict_impact_xy)


def state(height_m=0.0, xy=(0.0, 0.0), velocity=(0.0, 0.0, 0.0)):
    return VehicleState(position=np.array([xy[0], xy[1], height_m + 13.49]), rotation=np.eye(3),
                        velocity=np.array(velocity, float), rates=np.zeros(3),
                        lox_kg=4917.0, rp1_kg=2083.0, rcs_gas_kg=150.0)


# ---------------------------------------------------------------------------- unit checks
def test_geodetic_target_converts_to_local_enu():
    site = {"latitude_deg": 28.485712, "longitude_deg": -80.542963, "ellipsoid_height_m": -26.0}
    frame = LocalFrame.from_site(site)
    e, n, u = frame.geodetic_to_enu(site["latitude_deg"], site["longitude_deg"] + 0.001, -20.0)
    assert e > 85.0
    assert abs(n) < 1.0
    assert abs(u - 6.0) < 1e-2


def test_envelope():
    assert check_envelope(MissionConfig(target_xy=np.array([150.0, 0.0]), target_altitude_m=300.0))[0]
    assert not check_envelope(MissionConfig(target_xy=np.array([1060.0, 1060.0]), target_altitude_m=600.0))[0]
    assert not check_envelope(MissionConfig(target_xy=np.array([50.0, 0.0]), target_altitude_m=100.0))[0]
    assert not check_envelope(MissionConfig(target_xy=np.array([50.0, 0.0]), target_altitude_m=900.0))[0]
    # on the limit, after a geodetic round trip (found by the twin suite's envelope-edge case)
    assert check_envelope(MissionConfig(target_xy=np.array([0.0, -200.0]), target_altitude_m=600.0 + 1e-7))[0]


def test_idle_then_ascent_and_target_error_is_3d():
    g = MissionGuidance(MissionConfig(target_xy=np.array([30.0, 40.0]), target_altitude_m=300.0))
    sp = g.step(0.0, state())
    assert g.phase == IDLE and sp.engine_mask == 0
    sp = g.step(2.1, state())
    assert g.phase == ASCENT and sp.mode == 1 and sp.engine_mask == 1
    assert abs(g.target_error(state(height_m=0.0)) - math.sqrt(30 ** 2 + 40 ** 2 + (300 - 13.49) ** 2)) < 1e-6


def test_abort_on_the_pad_ends_without_flying():
    g = MissionGuidance(MissionConfig(target_xy=np.array([100.0, 0.0]), target_altitude_m=300.0))
    g.step(0.0, state())
    g.abort_to_land(0.5, state(), "cancelled")
    assert g.done and not g.result["success"]


def test_abort_in_the_ascent_reaims_over_the_pad():
    g = MissionGuidance(MissionConfig(target_xy=np.array([100.0, 0.0]), target_altitude_m=300.0))
    g.step(0.0, state())
    g.step(2.1, state())
    g.abort_to_land(5.0, state(height_m=50.0, velocity=(0, 0, 10)), "cancelled")
    sp = g.step(5.02, state(height_m=50.2, velocity=(0, 0, 10)))
    assert g.phase == ASCENT and sp.engine_mask == 1
    assert np.allclose(g.target, [0.0, 0.0, 250.0])


def test_impact_predictor_falls_short_with_drag_and_shorter_with_the_landing_burn():
    s = state(height_m=300.0, velocity=(-20.0, 0.0, 0.0))
    s.position[0] = 200.0
    vac = predict_impact_xy(s, 0.0, 3.0)
    drag = predict_impact_xy(s, 20.0, 3.0)
    burn = predict_impact_xy(s, 20.0, 3.0, throttle_plan=0.55)
    t_fall = math.sqrt(2 * 300.0 / 9.8)
    assert abs(vac[0] - (200.0 - 20.0 * t_fall)) < 2.0
    assert vac[0] < drag[0] < burn[0]
