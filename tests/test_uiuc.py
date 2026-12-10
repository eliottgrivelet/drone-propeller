from pathlib import Path

import numpy as np
import pytest

from prop.uiuc import load_static, load_run

UIUC = Path(__file__).resolve().parents[1] / "data" / "uiuc"


def test_static_parses():
    d = load_static(UIUC / "apce_12x6_static_0629od.txt")
    assert len(d["rpm"]) > 5 and (d["ct"] > 0).all() and (d["cp"] > 0).all()


def test_run_parses_rpm_from_name():
    d = load_run(UIUC / "apce_14x7_1010od_5015.txt")
    assert d["rpm"] == 5015.0
    assert len(d["j"]) > 5 and np.all(np.diff(d["j"]) > 0)
    assert set(d) >= {"j", "ct", "cp", "eta"}


def test_missing_file_names_path():
    with pytest.raises(FileNotFoundError, match="apce_99x9"):
        load_static(UIUC / "apce_99x9_static.txt")
