import copy

import numpy as np
import pytest

from prop.geometry import load_pe0
from prop.motor import MN3508, Battery, hover_point, hover_time_min, motor_current, operating_point
from tests.test_geometry import F14


@pytest.fixture(scope="module")
def b14():
    return load_pe0(F14)


def test_no_load_current():                     # spinning freely: torque zero, current i0
    m = MN3508
    rpm = m.kv_rpm_per_v * (14.8 - m.i0_a * m.r_ohm)
    assert abs(motor_current(m, 14.8, rpm) - m.i0_a) < 1e-6


def test_hover_time_formula():
    assert abs(hover_time_min(Battery(4, 5000), 20.0) - 0.8 * 5 / 20 * 60) < 1e-9


def test_battery_mass_scales():
    assert abs(Battery(4, 10000).mass_kg - 2 * Battery(4, 5000).mass_kg) < 1e-9
    assert 0.4 < Battery(4, 5000).mass_kg < 0.6


def test_operating_point_balances(b14):
    op = operating_point(MN3508, 14.8, b14)
    assert op is not None and 0 < op["rpm"] < MN3508.kv_rpm_per_v * 14.8
    assert op["thrust_n"] > 0 and op["current_a"] > MN3508.i0_a


def test_too_big_prop_flagged(b14):             # a blade with twice the chord
    big = copy.deepcopy(b14)
    big.chord_m = 2 * b14.chord_m
    big.name = "14x7E-double-chord"
    op = operating_point(MN3508, 14.8, big)
    assert op is None or op["over_limit"]


def test_hover_point_carries_weight(b14):
    hp = hover_point(MN3508, Battery(4, 5000), b14, 3.0)
    assert abs(hp["thrust_n"] - 3.0 * 9.81 / 4) < 0.05
    assert 0 < hp["throttle"] < 1


def test_battery_current_matches_tmotor_half_throttle():
    # T-Motor measured 3.7 A from the battery at 50% throttle, 3,800 rpm, 14.8 V (14x4.8 prop).
    # At half voltage the motor current is about twice that; the speed controller passes power.
    from prop.motor import battery_current
    m = MN3508
    v_motor = 0.5 * 14.8
    i_motor = 2 * 3.7
    rpm = m.kv_rpm_per_v * (v_motor - i_motor * m.r_ohm)
    assert abs(rpm - 3800) / 3800 < 0.02
    assert abs(battery_current(v_motor, i_motor, 14.8) - 3.7) < 1e-9


def test_hover_reports_battery_current(b14):
    hp = hover_point(MN3508, Battery(4, 5000), b14, 3.0)
    assert hp["battery_current_a"] < hp["current_a"]
