"""ESKF building blocks: sensor frames from the URDF and the barometric height model. The
filter's closed-loop behaviour is tested in Godot (tests/flight, `pixi run test-sim`)."""

from pathlib import Path

import numpy as np

from rocket_estimation.eskf import isa_height
from rocket_estimation.frames import UrdfFrames

ROOT = Path(__file__).resolve().parents[2]
URDF = ROOT / "rocket_description" / "urdf" / "rocket_lander.urdf"


def isa_pressure(h):
    return 101325.0 * (1.0 - 0.0065 * h / 288.15) ** (9.80665 / (287.053 * 0.0065))


def test_urdf_frames():
    f = UrdfFrames(URDF)
    assert np.allclose(f.in_base("imu_a_link")[0], [0, 0, -3])
    p, R = f.in_base("radar_altimeter_down_link")
    assert np.allclose(p, [0.08, 2.1, -13.1], atol=1e-3)
    assert np.allclose(R @ [1, 0, 0], [0, 0, -1], atol=1e-3)            # looks straight down


def test_baro_height_inverts_the_isa():
    assert abs(isa_height(isa_pressure(250.0)) - 250.0) < 1e-6
