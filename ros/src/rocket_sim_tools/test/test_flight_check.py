"""The flight check reads the target from the guidance's status lines (both formats)."""

import numpy as np

from rocket_sim_tools.checks.flight import _target


def test_target_from_mission_status():
    t, tol = _target([{"detail": "IDLE: on the pad, target (150, 0, 300) m, tolerance 25 m"}])
    assert np.allclose(t, [150, 0, 300]) and tol == 25.0
    t, tol = _target([{"detail": "IDLE: target [100.17, 0.0004] m, apex 599.999 m"}])
    assert np.allclose(t, [100.17, 0.0004, 599.999]) and tol == 25.0


def test_hop_has_no_target():
    assert _target([{"detail": "IDLE: on the pad, h 0.01 m"}])[0] is None
