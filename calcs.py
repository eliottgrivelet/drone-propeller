"""Rechecks every headline number in calcs.md. Run from the repo root: uv run calcs.py

Each check reruns the model and stops the script if the result no longer matches calcs.md.
"""
import choose
import validate
from prop.geometry import load_pe0
from prop.motor import G, MN3508, Battery, hover_point, hover_time_min


def check(name, value, expected, tol=0.01, absolute=False):
    """Print a value and stop if it is further than `tol` from calcs.md (relative unless absolute)."""
    err = abs(value - expected) if absolute else abs(value - expected) / abs(expected)
    ok = err <= tol
    print(f"{'ok  ' if ok else 'FAIL'} {name}: {value:.4g} (calcs.md: {expected:g})")
    if not ok:
        raise SystemExit(f"{name} does not match calcs.md")


# ---- 4. Validation: mean error from 3,000 rpm, percentage points ----------------
results = validate.main(sensitivity=False)
print()
TABLE = {("12x6", "NeuralFoil"): (-15.8, -6.5), ("12x6", "textbook"): (-9.3, -2.0),
         ("14x7", "NeuralFoil"): (-12.1, -6.9), ("14x7", "textbook"): (-10.4, -3.1),
         ("16x8", "NeuralFoil"): (-9.9, -5.5), ("16x8", "textbook"): (-10.8, -0.6)}
for (size, method), (ct, cp) in TABLE.items():
    err = results[(size, method)]
    check(f"{size} {method} CT mean error, %", validate.summary(err, 1)[0], ct, tol=0.1, absolute=True)
    check(f"{size} {method} CP mean error, %", validate.summary(err, 2)[0], cp, tol=0.1, absolute=True)

# ---- 5. Motor and battery --------------------------------------------------------
check("MN3508 at 50% throttle (7.4 V, 7.4 A), rpm", 580 * (7.4 - 7.4 * 0.110), 3820, tol=0.002)
check("motor voltage at T-Motor's full throttle, V", 6100 / 580 + 15.2 * 0.110, 12.2, tol=0.005)
check("8,000 mAh pack mass, kg", Battery(4, 8000).mass_kg, 0.79, tol=0.01)

# ---- 6. Choice -------------------------------------------------------------------
check("drone mass, kg", choose.MASS_KG, 3.30, tol=0.005)
blade = load_pe0(choose.HERE / "data" / "apc" / f"{choose.CHOSEN}-PERF.PE0")
hp = hover_point(MN3508, choose.BATTERY, blade, choose.MASS_KG)
check("14x5.5 MR hover time, min", hover_time_min(choose.BATTERY, 4 * hp["battery_current_a"]), 18.6)
check("14x5.5 MR hover rpm", hp["rpm"], 4162, tol=0.005)
m = choose.mount_check(choose.CHOSEN, choose.THROTTLE_CAP)
check("top thrust at 98% throttle, kgf", m["top_n"] / G, 1.68)
check("motor current at 98% throttle, A", m["current_a"], 17.9)
check("thrust-to-weight at 98% throttle", m["tw"], 2.04)
check("mount thrust safety factor", m["sf_thrust"], 11.0)
check("mount landing safety factor", m["sf_landing"], 11.7)
print("\nAll checks pass.")
