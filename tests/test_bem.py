import numpy as np
import pytest

from prop.bem import solve
from prop.geometry import load_pe0
from tests.test_geometry import F14


@pytest.fixture(scope="module")
def b14():
    return load_pe0(F14)


def test_no_spin_no_thrust(b14):
    assert solve(b14, 0.0).thrust_n == 0.0


def test_static_ct_nearly_constant(b14):
    # Thrust grows with rpm squared in hover, apart from the Reynolds-number effect on the
    # airfoils (UIUC measured +2.3% in CT from 4,000 to 6,000 rpm; the model gives about +10%,
    # reported in calcs.md section 4). This catches a wrong power of rpm, not that.
    r1, r2 = solve(b14, 4000), solve(b14, 6000)
    assert abs(r1.ct - r2.ct) / r2.ct < 0.12


def test_not_better_than_ideal(b14):                  # figure of merit below 1
    r = solve(b14, 5000)
    area = np.pi * (b14.diameter_m / 2) ** 2
    ideal = r.thrust_n ** 1.5 / np.sqrt(2 * 1.225 * area)
    assert 0.4 < ideal / r.power_w < 0.85


def test_tip_loss_lowers_thrust(b14):
    assert solve(b14, 5000, tip_loss=False).thrust_n > solve(b14, 5000).thrust_n


def test_windmilling_is_finite(b14):                  # far past zero thrust
    r = solve(b14, 4000, v_ms=40.0)
    assert np.isfinite(r.thrust_n) and r.thrust_n <= 0


def test_forward_flight_efficiency(b14):              # a real operating point: 0 < eta < 1
    r = solve(b14, 5000, v_ms=15.0)
    assert r.thrust_n > 0 and 0.3 < r.eta < 0.95
