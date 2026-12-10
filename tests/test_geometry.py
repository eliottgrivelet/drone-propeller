from pathlib import Path

import numpy as np
import pytest

from prop.geometry import load_pe0

APC = Path(__file__).resolve().parents[1] / "data" / "apc"
F14 = APC / "14x7E-PERF.PE0"


def test_apc_14x7_size():
    b = load_pe0(F14)
    assert abs(b.diameter_m - 14 * 0.0254) < 1e-3
    assert b.n_blades == 2


def test_hub_rows_dropped():
    b = load_pe0(F14)
    assert b.r_m.min() >= 0.15 * b.diameter_m / 2 - 1e-9
    assert (b.chord_m > 0).all()


def test_pitch_matches_name():
    b = load_pe0(F14)
    r75 = 0.75 * b.diameter_m / 2
    beta75 = np.interp(r75, b.r_m, b.beta_rad)
    pitch_in = 2 * np.pi * r75 * np.tan(beta75) / 0.0254
    assert abs(pitch_in - 7) < 0.7


def test_airfoil_blend():
    b = load_pe0(F14)                       # E63 until 1.20 in, APC12 from 5.12 in
    assert (b.airfoil1, b.airfoil2) == ("E63", "APC12")
    assert b.blend[0] < 0.1 and b.blend[-1] == 1.0
    assert ((0 <= b.blend) & (b.blend <= 1)).all()
    assert 0.05 < b.thickness[-1] < 0.15


def test_missing_file():
    with pytest.raises(FileNotFoundError):
        load_pe0(APC / "nope-PERF.PE0")
