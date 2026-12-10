"""Brushless motor and battery.

A brushless DC motor at steady speed is, to a good approximation, three equations:

    back-EMF          E = rpm / KV                   (volts)
    current           I = (V - E) / R                (V = voltage the controller applies)
    shaft torque      Q = Kt (I - I0),  Kt = 60 / (2 pi KV)   (newton-metres per amp)

R is the winding resistance and I0 the current it draws spinning with nothing on it (friction and
iron losses). The motor and propeller settle at the RPM where the motor's torque equals the
propeller's.

The speed controller (ESC) chops the battery voltage to give the motor a lower average voltage, and
passes power through: at half voltage the battery supplies about half the motor's current. So the
battery current is the motor's electrical power over the battery voltage.

Full throttle: in T-Motor's own test of this motor (14.8 V supply, 100%), it ran at 6,100 rpm on
15.2 A. Working backwards, the motor saw 6100/580 + 15.2 x 0.110 = 12.2 V, not 14.8 V; the rest is
lost in the speed controller, wiring and supply. The model uses that 12.2 V (82% of 14.8 V) as full
throttle. It describes the drive, measured by T-Motor, and is not fitted to any propeller result.
"""
from dataclasses import dataclass

import numpy as np
from scipy.optimize import brentq

from .airfoil import polar_neuralfoil
from .bem import solve

G = 9.81
FULL_THROTTLE = 12.2 / 14.8       # fraction of battery voltage the motor gets at 100% (see above)


@dataclass
class Motor:
    name: str
    kv_rpm_per_v: float
    r_ohm: float
    i0_a: float
    i_max_a: float          # maximum continuous current
    p_max_w: float          # maximum continuous electrical power

    @property
    def kt(self) -> float:
        return 60 / (2 * np.pi * self.kv_rpm_per_v)


# T-Motor's MN3508 KV580 spec block (store.tmotor.com/goods-354-MN3508.html, read 2026-12-10):
# 110 mOhm, idle current 0.4 A at 10 V, 18 A and 400 W maximum continuous for 180 s.
MN3508 = Motor("T-Motor MN3508 KV580", 580.0, 0.110, 0.4, 18.0, 400.0)


@dataclass
class Battery:
    cells: int = 4
    capacity_mah: float = 5000.0
    wh_per_kg: float = 150.0        # typical lithium-polymer pack, checked against real pack masses
    usable: float = 0.8             # stop at 80% used, to protect the cells

    @property
    def voltage(self) -> float:
        return 3.7 * self.cells     # nominal

    @property
    def energy_wh(self) -> float:
        return self.voltage * self.capacity_mah / 1000

    @property
    def mass_kg(self) -> float:
        return self.energy_wh / self.wh_per_kg


def motor_current(motor: Motor, voltage: float, rpm: float) -> float:
    return (voltage - rpm / motor.kv_rpm_per_v) / motor.r_ohm


def battery_current(motor_voltage: float, motor_current_a: float, battery_voltage: float) -> float:
    return motor_voltage * motor_current_a / battery_voltage


def operating_point(motor: Motor, voltage: float, blade, throttle: float = 1.0, polar=polar_neuralfoil,
                    v_ms: float = 0.0) -> dict | None:
    """Where motor torque equals propeller torque at this throttle (voltage = the battery's).
    None if no RPM balances."""
    v = throttle * FULL_THROTTLE * voltage
    top = motor.kv_rpm_per_v * (v - motor.i0_a * motor.r_ohm)      # free-running speed

    def gap(rpm):
        q_motor = motor.kt * (motor_current(motor, v, rpm) - motor.i0_a)
        return q_motor - solve(blade, rpm, v_ms, polar=polar).torque_nm

    lo = 0.02 * top
    if top <= 0 or gap(lo) <= 0:
        return None
    rpm = brentq(gap, lo, top, xtol=0.5)
    r = solve(blade, rpm, v_ms, polar=polar)
    i = motor_current(motor, v, rpm)
    p = v * i
    return {"rpm": rpm, "current_a": i, "thrust_n": r.thrust_n, "shaft_power_w": r.power_w,
            "elec_power_w": p, "throttle": throttle, "battery_current_a": battery_current(v, i, voltage),
            "over_limit": bool(i > motor.i_max_a or p > motor.p_max_w)}


def hover_point(motor: Motor, battery: Battery, blade, mass_kg: float, n_motors: int = 4,
                polar=polar_neuralfoil) -> dict:
    """The RPM where each propeller carries its share of the weight, and what the motor needs for it."""
    need = mass_kg * G / n_motors
    rpm = brentq(lambda x: solve(blade, x, polar=polar).thrust_n - need, 300, 20000, xtol=0.5)
    r = solve(blade, rpm, polar=polar)
    i = r.torque_nm / motor.kt + motor.i0_a
    v = i * motor.r_ohm + rpm / motor.kv_rpm_per_v
    return {"rpm": rpm, "thrust_n": r.thrust_n, "current_a": i, "voltage": v,
            "elec_power_w": v * i, "throttle": v / (battery.voltage * FULL_THROTTLE),
            "battery_current_a": battery_current(v, i, battery.voltage),
            "g_per_w": r.thrust_n / G * 1000 / (v * i)}


def hover_time_min(battery: Battery, current_total_a: float) -> float:
    return battery.usable * battery.capacity_mah / 1000 / current_total_a * 60
