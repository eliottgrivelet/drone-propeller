import numpy as np

from prop.airfoil import naca4, section_coords, polar_neuralfoil, polar_simple, PolarTable
from prop.geometry import load_pe0
from tests.test_geometry import F14

N4412 = naca4(0.04, 0.4, 0.12)


def thickness_of(xy):
    x, y = xy[:, 0], xy[:, 1]
    le = np.argmin(x)
    xs = np.linspace(0.01, 0.99, 99)
    up = np.interp(xs, x[:le + 1][::-1], y[:le + 1][::-1])
    lo = np.interp(xs, x[le:], y[le:])
    return (up - lo).max()


def test_simple_lift_slope():
    cl, _ = polar_simple(N4412, np.radians([0.0, 5.0]), np.array([1e5, 1e5]))
    assert abs((cl[1] - cl[0]) / np.radians(5) - 2 * np.pi) < 0.01


def test_neuralfoil_naca4412_reasonable():
    cl, cd = polar_neuralfoil(N4412, np.radians([4.0]), np.array([1e5]))
    assert 0.6 < cl[0] < 1.1 and 0.008 < cd[0] < 0.04


def test_any_angle_is_finite():                       # past stall, either direction
    a = np.radians(np.linspace(-90, 90, 37))
    for f in (polar_neuralfoil, polar_simple):
        cl, cd = f(N4412, a, np.full_like(a, 5e4))
        assert np.isfinite(cl).all() and np.isfinite(cd).all() and (cd > 0).all()


def test_section_thickness_scaled():
    assert abs(thickness_of(section_coords(1.0, 0.10)) - 0.10) < 0.005
    assert abs(thickness_of(section_coords(0.0, 0.08)) - 0.08) < 0.005


def test_table_matches_direct_call():
    b = load_pe0(F14)
    r = np.array([0.6 * b.radius_m])
    t = PolarTable(b, r, polar_neuralfoil)
    xy = section_coords(np.interp(r[0], b.r_m, b.blend), np.interp(r[0], b.r_m, b.thickness))
    a, re = np.radians([5.3]), np.array([8.7e4])
    cl_t, cd_t = t.lookup(a, re)
    cl_d, cd_d = polar_neuralfoil(xy, a, re)
    assert abs(cl_t[0] - cl_d[0]) < 0.03 and abs(cd_t[0] - cd_d[0]) / cd_d[0] < 0.08
