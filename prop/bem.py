"""Blade element momentum (BEM) model of a propeller in hover or axial flight.

The blade is cut into sections. At each one the air arrives at an inflow angle phi, made of the
axial speed (flight speed plus the speed the propeller adds, V + v) and the tangential speed (blade
speed less the swirl it leaves behind, Omega*r - u):

    tan(phi) = (V + v) / (Omega*r - u)          alpha = beta - phi          W^2 = (V+v)^2 + (Omega*r-u)^2

Blade element: the section's lift and drag, resolved along and across the axis, give its thrust and
torque:
    dT = 1/2 rho W^2 B c (cl cos phi - cd sin phi) dr
    dQ = 1/2 rho W^2 B c (cl sin phi + cd cos phi) r dr

Momentum: the same annulus of air, of area 2*pi*r*dr, is pushed back and swirled:
    dT = 4 pi r rho (V + v) v F dr               dQ = 4 pi r^3 rho (V + v) (u / r) F dr

F is Prandtl's tip loss: near the tip air leaks round from the high-pressure side, so the annulus
does less work than momentum theory alone says.

Setting the two dT equal gives v = k (V + v), and the two dQ give u = a' Omega r, with
    k  = sigma Cx / (4 F sin^2 phi)              a' = k' / (1 + k'),  k' = sigma Cy / (4 F sin phi cos phi)
    sigma = B c / (2 pi r) (local solidity),  Cx = cl cos phi - cd sin phi,  Cy = cl sin phi + cd cos phi
so v = k V / (1 - k). Putting that back in tan(phi) gives one equation in phi for each section:

    R(phi) = V cos phi - (1 - k) Omega r (1 - a') sin phi = 0

It holds in hover too: with V = 0 the root is where k = 1. The root is found with a bracketed
solver (Brent's method); a section with no sign change gets the phi that makes |R| smallest and is
flagged.
"""
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import brentq

from .airfoil import PolarTable, polar_neuralfoil
from .geometry import Blade

_TABLES: dict = {}


@dataclass
class Result:
    thrust_n: float
    torque_nm: float
    power_w: float
    ct: float
    cp: float
    eta: float
    rpm: float
    v_ms: float
    unconverged: int = 0              # sections where no root was bracketed
    sections: dict = field(default_factory=dict, repr=False)


def stations(blade: Blade, n_sections: int) -> tuple[np.ndarray, np.ndarray]:
    """Section mid-radii and widths: cosine spacing, closer near the tip where loading changes fast.
    Mid-points keep the tip itself (where F = 0) out of the sum."""
    r0, R = blade.r_m[0], blade.radius_m
    edges = r0 + (R - r0) * np.sin(np.linspace(0, np.pi / 2, n_sections + 1))
    return (edges[:-1] + edges[1:]) / 2, np.diff(edges)


def _table(blade: Blade, n_sections: int, polar) -> PolarTable:
    key = (blade.name, n_sections, polar.__name__)
    if key not in _TABLES:
        _TABLES[key] = PolarTable(blade, stations(blade, n_sections)[0], polar)
    return _TABLES[key]


def solve(blade: Blade, rpm: float, v_ms: float = 0.0, polar=polar_neuralfoil, n_sections: int = 40,
          tip_loss: bool = True, rho: float = 1.225, mu: float = 1.81e-5) -> Result:
    n = rpm / 60.0
    D = blade.diameter_m
    if rpm <= 0:
        return Result(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, rpm, v_ms)
    omega = 2 * np.pi * n
    B, R = blade.n_blades, blade.radius_m
    r, dr = stations(blade, n_sections)
    c = np.interp(r, blade.r_m, blade.chord_m)
    beta = np.interp(r, blade.r_m, blade.beta_rad)
    sigma = B * c / (2 * np.pi * r)
    table = _table(blade, n_sections, polar)
    V = float(v_ms)

    def parts(phi, i):
        """Everything at section i for inflow angle phi (phi may be an array)."""
        s, co = np.sin(phi), np.cos(phi)
        if tip_loss:
            F = 2 / np.pi * np.arccos(np.clip(np.exp(-B * (R - r[i]) / (2 * r[i] * np.abs(s))), 0, 1))
            F = np.maximum(F, 1e-6)
        else:
            F = np.ones_like(phi)
        # The Reynolds number needs W, which needs a'. Two passes: first with a' = 0, then with
        # the a' that gives (a' is small, so this is converged to well under 1%).
        ap = np.zeros_like(phi)
        for _ in range(2):
            W = omega * r[i] * (1 - ap) / np.maximum(np.abs(co), 1e-3)
            cl, cd = table_lookup(i, beta[i] - phi, rho * W * c[i] / mu)
            Cx, Cy = cl * co - cd * s, cl * s + cd * co
            k = sigma[i] * Cx / (4 * F * s**2)
            kp = sigma[i] * Cy / (4 * F * s * co)
            ap = kp / (1 + kp)
        return k, ap, Cx, Cy, F

    def table_lookup(i, alpha, re):
        alpha = np.atleast_1d(alpha)
        re = np.broadcast_to(np.atleast_1d(re), alpha.shape)
        out_cl, out_cd = np.empty_like(alpha), np.empty_like(alpha)
        sub = _Sub(table, i)
        out_cl[:], out_cd[:] = sub.lookup(alpha, re)
        return out_cl, out_cd

    def residual(phi, i):
        k, ap, *_ = parts(np.atleast_1d(phi), i)
        return float((V * np.cos(phi) - (1 - k) * omega * r[i] * (1 - ap) * np.sin(phi))[0])

    phis = np.empty(n_sections)
    bad = 0
    grid = np.linspace(1e-4, np.pi / 2 - 1e-4, 240)
    for i in range(n_sections):
        k, ap, *_ = parts(grid, i)
        rg = V * np.cos(grid) - (1 - k) * omega * r[i] * (1 - ap) * np.sin(grid)
        ok = np.isfinite(rg)
        sign = np.where(ok[:-1] & ok[1:] & (np.sign(rg[:-1]) != np.sign(rg[1:])))[0]
        if len(sign):
            j = sign[0]
            phis[i] = brentq(residual, grid[j], grid[j + 1], args=(i,), xtol=1e-10)
        else:                      # no root: take the closest approach and flag it
            phis[i] = grid[np.nanargmin(np.where(ok, np.abs(rg), np.inf))]
            bad += 1

    # forces at the solved inflow angles
    dT = np.empty(n_sections)
    dQ = np.empty(n_sections)
    W_all, a_all, re_all = (np.empty(n_sections) for _ in range(3))
    for i in range(n_sections):
        phi = phis[i]
        k, ap, Cx, Cy, F = (x[0] for x in parts(np.atleast_1d(phi), i))
        wt = omega * r[i] * (1 - ap)                       # tangential speed at the blade
        wa = wt * np.tan(phi)                              # axial speed V + v
        W = np.hypot(wt, wa)
        re = rho * W * c[i] / mu
        q = 0.5 * rho * W**2 * B * c[i]
        dT[i] = q * Cx * dr[i]
        dQ[i] = q * Cy * r[i] * dr[i]
        W_all[i], a_all[i], re_all[i] = W, beta[i] - phi, re

    T, Q = float(dT.sum()), float(dQ.sum())
    P = Q * omega
    ct = T / (rho * n**2 * D**4)
    cp = P / (rho * n**3 * D**5)
    eta = T * V / P if (V > 0 and P > 0) else 0.0
    return Result(T, Q, P, ct, cp, eta, rpm, V, bad,
                  {"r": r, "phi": phis, "alpha": a_all, "re": re_all, "W": W_all, "dT": dT, "dQ": dQ})


class _Sub:
    """One section's slice of the polar table."""

    def __init__(self, table: PolarTable, i: int):
        self.t, self.i = table, i

    def lookup(self, alpha, re):
        t = self.t
        lr = np.clip(np.log(np.maximum(re, 1.0)), t.LOG_RES[0], t.LOG_RES[-1])
        a = np.asarray(alpha, float)
        ai = np.clip((a - t.ALPHAS[0]) / (t.ALPHAS[1] - t.ALPHAS[0]), 0, len(t.ALPHAS) - 1.000001)
        ri = np.clip((lr - t.LOG_RES[0]) / (t.LOG_RES[1] - t.LOG_RES[0]), 0, len(t.LOG_RES) - 1.000001)
        i0, j0 = ai.astype(int), ri.astype(int)
        fa, fr = ai - i0, ri - j0
        out = []
        for tab in (t.cl[self.i], t.cd[self.i]):
            out.append((1 - fa) * (1 - fr) * tab[i0, j0] + fa * (1 - fr) * tab[i0 + 1, j0]
                       + (1 - fa) * fr * tab[i0, j0 + 1] + fa * fr * tab[i0 + 1, j0 + 1])
        cl, cd = out
        deep = np.abs(a) > np.radians(30.0)
        return np.where(deep, np.sin(2 * a), cl), np.where(deep, 2 * np.sin(a) ** 2 + 0.02, cd)
