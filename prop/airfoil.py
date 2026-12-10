"""Lift and drag of each blade section.

Each section's airfoil is APC's blend of the Eppler E63 (near the hub) and the APC12 (= NACA 4412,
further out), scaled to the section's thickness. Two ways to get its lift and drag:

- polar_neuralfoil: NeuralFoil, trained on XFoil, at the section's real Reynolds number.
- polar_simple: the textbook thin-airfoil line, cl = 2*pi*(alpha - alpha0), with a constant-plus-
  quadratic drag. Kept to show what the better airfoil data buys.

Past +-20 degrees both blend into flat-plate values (cl = sin 2a, cd = 2 sin^2 a + 0.02): NeuralFoil
is trained on attached and mildly stalled flow, and a flat plate is the usual model for deep stall.
"""
from pathlib import Path

import neuralfoil as nf
import numpy as np

AIRFOILS = Path(__file__).resolve().parents[1] / "data" / "airfoils"
STALL_START, STALL_FULL = np.radians(20.0), np.radians(30.0)
ALPHA0_SIMPLE = np.radians(-4.0)       # zero-lift angle of a NACA 4412
CL_MAX_SIMPLE = 1.2


def naca4(m: float, p: float, t: float, n: int = 81) -> np.ndarray:
    """NACA 4-digit coordinates, trailing edge -> upper surface -> leading edge -> lower -> TE."""
    beta = np.linspace(0, np.pi, n)
    x = (1 - np.cos(beta)) / 2
    yt = 5 * t * (0.2969 * np.sqrt(x) - 0.126 * x - 0.3516 * x**2 + 0.2843 * x**3 - 0.1036 * x**4)
    yc = np.where(x < p, m / p**2 * (2 * p * x - x**2), m / (1 - p) ** 2 * (1 - 2 * p + 2 * p * x - x**2))
    upper = np.column_stack([x, yc + yt])[::-1]
    lower = np.column_stack([x, yc - yt])[1:]
    return np.vstack([upper, lower])


def read_dat(path: Path) -> np.ndarray:
    rows = []
    for line in Path(path).read_text().splitlines()[1:]:
        parts = line.split()
        if len(parts) == 2:
            rows.append([float(parts[0]), float(parts[1])])
    return np.array(rows)


def _surfaces(xy: np.ndarray, xs: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    le = np.argmin(xy[:, 0])
    up = xy[: le + 1][::-1]
    lo = xy[le:]
    return np.interp(xs, up[:, 0], up[:, 1]), np.interp(xs, lo[:, 0], lo[:, 1])


_XS = (1 - np.cos(np.linspace(0, np.pi, 81))) / 2
_BASE = {}


def _base(name: str) -> tuple[np.ndarray, np.ndarray]:
    if name not in _BASE:
        xy = naca4(0.04, 0.4, 0.12) if name == "APC12" else read_dat(AIRFOILS / "e63.dat")
        _BASE[name] = _surfaces(xy, _XS)
    return _BASE[name]


def section_coords(blend: float, thickness: float, airfoil1: str = "E63", airfoil2: str = "APC12") -> np.ndarray:
    """The section's airfoil: the two airfoils blended, then scaled so its thickness/chord is `thickness`.

    Scaling keeps the camber line and stretches the thickness about it."""
    u1, l1 = _base(airfoil1)
    u2, l2 = _base(airfoil2)
    up = (1 - blend) * u1 + blend * u2
    lo = (1 - blend) * l1 + blend * l2
    camber, half = (up + lo) / 2, (up - lo) / 2
    half = half * thickness / (2 * half).max()
    upper = np.column_stack([_XS, camber + half])[::-1]
    lower = np.column_stack([_XS, camber - half])[1:]
    return np.vstack([upper, lower])


def _deep_stall(alpha, cl, cd):
    a = np.abs(alpha)
    w = np.clip((a - STALL_START) / (STALL_FULL - STALL_START), 0.0, 1.0)
    cl_fp, cd_fp = np.sin(2 * alpha), 2 * np.sin(alpha) ** 2 + 0.02
    return (1 - w) * cl + w * cl_fp, (1 - w) * cd + w * cd_fp


def polar_neuralfoil(coords: np.ndarray, alpha_rad, re, n_crit: float = 9.0) -> tuple[np.ndarray, np.ndarray]:
    """n_crit sets how disturbed the incoming air is (XFoil's transition criterion): 9 is a quiet
    wind tunnel, lower is more turbulent air, which trips the boundary layer sooner."""
    alpha = np.atleast_1d(np.asarray(alpha_rad, float))
    re = np.broadcast_to(np.clip(np.atleast_1d(np.asarray(re, float)), 1e4, 5e6), alpha.shape)
    a_nf = np.clip(alpha, -STALL_FULL, STALL_FULL)        # NeuralFoil only inside its range
    out = nf.get_aero_from_coordinates(coords, np.degrees(a_nf), re, n_crit=n_crit, model_size="large")
    cl = np.asarray(out["CL"], float).reshape(alpha.shape)
    cd = np.maximum(np.asarray(out["CD"], float).reshape(alpha.shape), 1e-4)
    return _deep_stall(alpha, cl, cd)


def neuralfoil_with(n_crit: float):
    """polar_neuralfoil at another n_crit (for the sensitivity study only)."""
    def polar(coords, alpha_rad, re):
        return polar_neuralfoil(coords, alpha_rad, re, n_crit)
    polar.__name__ = f"polar_neuralfoil_ncrit{n_crit:g}"
    return polar


def polar_simple(coords: np.ndarray, alpha_rad, re) -> tuple[np.ndarray, np.ndarray]:
    alpha = np.atleast_1d(np.asarray(alpha_rad, float))
    cl = np.clip(2 * np.pi * (alpha - ALPHA0_SIMPLE), -CL_MAX_SIMPLE, CL_MAX_SIMPLE)
    cd = 0.012 + 0.02 * cl**2
    return _deep_stall(alpha, cl, cd)


class PolarTable:
    """Lift and drag of each section at the radii r_m, worked out once over a grid of angle of
    attack and Reynolds number, then interpolated. Saves calling NeuralFoil inside the solver."""

    ALPHAS = np.radians(np.arange(-30.0, 30.01, 1.0))
    LOG_RES = np.linspace(np.log(1e4), np.log(6e5), 9)

    def __init__(self, blade, r_m: np.ndarray, polar=polar_neuralfoil):
        self.n = len(r_m)
        a, lr = np.meshgrid(self.ALPHAS, self.LOG_RES, indexing="ij")
        self.cl = np.empty((self.n,) + a.shape)
        self.cd = np.empty_like(self.cl)
        for i, r in enumerate(r_m):
            xy = section_coords(float(np.interp(r, blade.r_m, blade.blend)),
                                float(np.interp(r, blade.r_m, blade.thickness)),
                                blade.airfoil1, blade.airfoil2)
            cl, cd = polar(xy, a.ravel(), np.exp(lr.ravel()))
            self.cl[i], self.cd[i] = cl.reshape(a.shape), cd.reshape(a.shape)

    def lookup(self, alpha_rad: np.ndarray, re: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """alpha and re hold one value per section."""
        alpha = np.asarray(alpha_rad, float)
        lr = np.clip(np.log(np.maximum(re, 1.0)), self.LOG_RES[0], self.LOG_RES[-1])
        ai = np.clip((alpha - self.ALPHAS[0]) / (self.ALPHAS[1] - self.ALPHAS[0]), 0, len(self.ALPHAS) - 1.000001)
        ri = (lr - self.LOG_RES[0]) / (self.LOG_RES[1] - self.LOG_RES[0])
        ri = np.clip(ri, 0, len(self.LOG_RES) - 1.000001)
        i0, j0 = ai.astype(int), ri.astype(int)
        fa, fr = ai - i0, ri - j0
        k = np.arange(self.n)

        def bilinear(t):
            return ((1 - fa) * (1 - fr) * t[k, i0, j0] + fa * (1 - fr) * t[k, i0 + 1, j0]
                    + (1 - fa) * fr * t[k, i0, j0 + 1] + fa * fr * t[k, i0 + 1, j0 + 1])

        cl, cd = bilinear(self.cl), bilinear(self.cd)
        deep = np.abs(alpha) > STALL_FULL                 # beyond the table: flat plate
        cl = np.where(deep, np.sin(2 * alpha), cl)
        cd = np.where(deep, 2 * np.sin(alpha) ** 2 + 0.02, cd)
        return cl, cd
