"""Readers for the UIUC Propeller Data Site files.

Static files: columns RPM, CT, CP (zero airspeed). Wind-tunnel files: columns J, CT, CP, eta at the
RPM written at the end of the file name (apce_14x7_1010od_5015.txt is 5,015 rpm)."""
import re
from pathlib import Path

import numpy as np


def _table(path: Path) -> np.ndarray:
    path = Path(path)
    if not path.exists():
        raise FileNotFoundError(f"no UIUC file at {path} (run: uv run fetch_data.py)")
    rows = []
    for line in path.read_text().splitlines():
        try:
            rows.append([float(x) for x in line.split()])
        except ValueError:          # the header line
            continue
    return np.array([r for r in rows if r])


def load_static(path) -> dict:
    t = _table(path)
    return {"rpm": t[:, 0], "ct": t[:, 1], "cp": t[:, 2]}


def load_run(path) -> dict:
    t = _table(path)
    t = t[np.argsort(t[:, 0])]       # some files list their last points out of order
    rpm = float(re.search(r"_(\d+)\.txt$", Path(path).name).group(1))
    return {"rpm": rpm, "j": t[:, 0], "ct": t[:, 1], "cp": t[:, 2], "eta": t[:, 3]}
