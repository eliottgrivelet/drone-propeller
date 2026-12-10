"""Blade geometry from APC's PE0 files.

A PE0 file lists stations along the blade (radius from the axis, inches) with the chord (inches),
the blade angle (the TWIST column, degrees, measured between the leading- and trailing-edge
datums) and the thickness ratio. It also names two airfoils: the blade is airfoil 1 out to a first
radius, blends to airfoil 2 by a second radius, and is airfoil 2 from there to the tip.
"""
import re
from dataclasses import dataclass
from pathlib import Path

import numpy as np

IN = 0.0254          # metres per inch
HUB_CUT = 0.15       # sections inside this fraction of the radius are left out (hub, root fairing)


@dataclass
class Blade:
    name: str
    diameter_m: float
    n_blades: int
    r_m: np.ndarray          # section radius
    chord_m: np.ndarray
    beta_rad: np.ndarray     # blade angle from the plane of rotation
    thickness: np.ndarray    # thickness / chord
    blend: np.ndarray        # 0 = airfoil1, 1 = airfoil2
    airfoil1: str
    airfoil2: str

    @property
    def radius_m(self) -> float:
        return self.diameter_m / 2


def load_pe0(path: Path) -> Blade:
    path = Path(path)
    if not path.exists():
        raise FileNotFoundError(f"no geometry file at {path} (run: uv run fetch_data.py)")
    text = path.read_text(errors="replace")
    rows = []
    for line in text.splitlines():
        parts = line.split()
        if len(parts) == 14:
            try:
                rows.append([float(p) for p in parts])
            except ValueError:
                pass
    t = np.array(rows)
    radius = float(re.search(r"RADIUS:\s+([\d.]+)", text).group(1))
    blades = int(re.search(r"BLADES:\s+(\d+)", text).group(1))
    a1 = re.search(r"AIRFOIL1:\s+([\d.]+),\s+(\S+)", text)
    a2 = re.search(r"AIRFOIL2:\s+([\d.]+),\s+(\S+)", text)
    r1, r2 = float(a1.group(1)), float(a2.group(1))

    r, chord, beta, thick = t[:, 0], t[:, 1], t[:, 8], t[:, 7]
    keep = (r >= HUB_CUT * radius) & (chord > 0)
    r, chord, beta, thick = r[keep], chord[keep], beta[keep], thick[keep]
    blend = np.clip((r - r1) / max(r2 - r1, 1e-9), 0.0, 1.0)
    return Blade(
        name=path.name.replace("-PERF.PE0", ""),
        diameter_m=2 * radius * IN,
        n_blades=blades,
        r_m=r * IN,
        chord_m=chord * IN,
        beta_rad=np.radians(beta),
        thickness=thick,
        blend=blend,
        airfoil1=a1.group(2),
        airfoil2=a2.group(2),
    )
