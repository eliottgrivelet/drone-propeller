"""Downloads the data this study uses into data/.

    uv run fetch_data.py

- UIUC Propeller Data Site, volume 4: measured static and wind-tunnel data for APC Thin Electric
  propellers (kept in the repo, with the source in data/SOURCES.md).
- APC Propellers: blade geometry files (PE0). APC publishes these so people can analyse its
  propellers with their own methods. They are downloaded here rather than kept in the repo.
- UIUC Airfoil Coordinates Database: the Eppler E63 airfoil.
"""
import io
import urllib.request
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
DATA = HERE / "data"
AGENT = {"User-Agent": "Mozilla/5.0 (propeller study script)"}

UIUC = "https://m-selig.ae.illinois.edu/props/volume-4/data/"
UIUC_FILES = {
    "12x6": ["static_0629od", "0630od_3040", "0631od_4030", "0632od_5007", "0633od_5042", "0634od_5993", "0635od_6044"],
    "14x7": ["static_1006od", "1007od_3016", "1008od_4015", "1009od_4029", "1010od_5015", "1011od_5049", "1012od_5963", "1013od_6038"],
    "16x8": ["static_2150od", "2151od_3018", "2152od_3994", "2153od_4043", "2154od_4968", "2155od_5027", "2156od_5960", "2157od_6010"],
}
APC_ZIP = "https://www.apcprop.com/wp-content/uploads/2026/02/PE0-FILES_WEB-202602.zipx"
# validation props, the multirotor (MR) range around the drone's size, and the nearest APC
# propeller to T-Motor's 14 x 4.8
APC_FILES = ["12x6E", "14x7E", "16x8E", "12x45MR", "12x55MR", "13x45MR", "13x55MR", "14x55MR",
             "15x55MR", "16x55MR", "14x47SF"]
E63 = "https://m-selig.ae.illinois.edu/ads/coord/e63.dat"


def get(url: str) -> bytes:
    with urllib.request.urlopen(urllib.request.Request(url, headers=AGENT), timeout=60) as r:
        return r.read()


def main() -> None:
    (DATA / "uiuc").mkdir(parents=True, exist_ok=True)
    (DATA / "apc").mkdir(parents=True, exist_ok=True)
    (DATA / "airfoils").mkdir(parents=True, exist_ok=True)
    for size, runs in UIUC_FILES.items():
        for run in runs:
            out = DATA / "uiuc" / f"apce_{size}_{run}.txt"
            if not out.exists():
                out.write_bytes(get(f"{UIUC}apce_{size}_{run}.txt"))
    missing = [n for n in APC_FILES if not (DATA / "apc" / f"{n}-PERF.PE0").exists()]
    if missing:
        # .zipx here is an ordinary zip with LZMA compression, which Python reads
        with zipfile.ZipFile(io.BytesIO(get(APC_ZIP))) as z:
            for n in missing:
                (DATA / "apc" / f"{n}-PERF.PE0").write_bytes(z.read(f"PE0-FILES_WEB/{n}-PERF.PE0"))
    e63 = DATA / "airfoils" / "e63.dat"
    if not e63.exists():
        e63.write_bytes(get(E63))
    print("data ready in", DATA)


if __name__ == "__main__":
    main()
