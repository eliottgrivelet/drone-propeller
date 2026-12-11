"""Ranks the APC multirotor propellers for the drone, checks the leader against project B's motor
mount, and compares with T-Motor's own test of this motor.

    uv run choose.py
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import brentq

from prop.geometry import load_pe0
from prop.motor import G, MN3508, Battery, hover_point, hover_time_min, operating_point

HERE = Path(__file__).resolve().parent
BATTERY = Battery(4, 8000)                        # Decision 3
DRY_KG = 3.0 - Battery(4, 5000).mass_kg           # project B's 3.0 kg includes a 5,000 mAh pack
MASS_KG = DRY_KG + BATTERY.mass_kg
CANDIDATES = ["12x45MR", "12x55MR", "13x45MR", "13x55MR", "14x55MR", "15x55MR", "16x55MR"]
IN_RANGE = ("13", "14", "15")
CHOSEN, THROTTLE_CAP = "14x55MR", 0.98             # Decision 4: capped so full throttle draws 18 A                     # the design's 13-15 inch range; 12 and 16 for context

# Project B (drone-motor-mount, version 4): load cases and safety factors from its FEA
MOUNT_THRUST_N, MOUNT_THRUST_SF = 35.3, 10.3      # 1.8 kgf x 2
MOUNT_LANDING_N, MOUNT_LANDING_SF = 29.4, 12.9    # 3.0 kg x 4 g / 4 arms

# T-Motor's test table, MN3508 KV580, 4S, T-Motor 14 x 4.8 carbon propeller (measured)
TMOTOR = {"throttle": [0.50, 0.65, 0.75, 0.85, 1.00], "current_a": [3.7, 7.0, 9.7, 12.9, 15.2],
          "thrust_g": [600, 930, 1150, 1350, 1520], "rpm": [3800, 4600, 4900, 5700, 6100]}


def evaluate(name: str) -> dict:
    blade = load_pe0(HERE / "data" / "apc" / f"{name}-PERF.PE0")
    hp = hover_point(MN3508, BATTERY, blade, MASS_KG)
    full = operating_point(MN3508, BATTERY.voltage, blade, 1.0)
    current = 4 * hp["battery_current_a"]
    row = {"prop": name, "in_range": name.startswith(IN_RANGE), "hover_rpm": hp["rpm"],
           "hover_gw": hp["g_per_w"], "hover_min": hover_time_min(BATTERY, current),
           "hover_a": current, "hover_throttle": hp["throttle"]}
    if full is None:
        row.update(top_kgf=0.0, tw=0.0, full_a=float("nan"), full_w=float("nan"), over=True)
    else:
        top = full["thrust_n"] / G
        row.update(top_kgf=top, tw=4 * top / MASS_KG, full_a=full["current_a"], full_w=full["elec_power_w"],
                   over=full["over_limit"])
    reasons = []
    if row["over"]:
        reasons.append(f"over {MN3508.i_max_a:.0f} A / {MN3508.p_max_w:.0f} W at full throttle")
    if row["tw"] < 2:
        reasons.append("thrust-to-weight under 2")
    row["out"] = "; ".join(reasons)
    # thrust-to-weight with the throttle capped so the motor draws at most its 18 A rating
    row["cap"] = 1.0
    if full is not None and full["current_a"] > MN3508.i_max_a:
        row["cap"] = brentq(lambda t: operating_point(MN3508, BATTERY.voltage, blade, t)["current_a"]
                            - MN3508.i_max_a, 0.3, 1.0, xtol=1e-3)
    capped = operating_point(MN3508, BATTERY.voltage, blade, row["cap"])
    row["tw_capped"] = 4 * capped["thrust_n"] / G / MASS_KG if capped else 0.0
    return row


def main() -> list[dict]:
    print(f"Drone {MASS_KG:.2f} kg with a 4S {BATTERY.capacity_mah:.0f} mAh pack; hover thrust "
          f"{MASS_KG / 4:.3f} kgf per motor\n")
    rows = [evaluate(n) for n in CANDIDATES]
    rows.sort(key=lambda r: (not r["in_range"], -r["hover_min"]))
    print(f"{'prop':9} {'hover rpm':>9} {'g/W':>5} {'hover min':>9} {'top kgf':>7} {'T/W':>5} "
          f"{'full A':>6} {'full W':>6} {'18 A cap':>8} {'T/W cap':>7}  verdict")
    for r in rows:
        verdict = r["out"] or ("candidate" if r["in_range"] else "outside 13-15 in, for context")
        print(f"{r['prop']:9} {r['hover_rpm']:9.0f} {r['hover_gw']:5.1f} {r['hover_min']:9.1f} "
              f"{r['top_kgf']:7.2f} {r['tw']:5.2f} {r['full_a']:6.1f} {r['full_w']:6.0f} {r['cap']:8.0%} "
              f"{r['tw_capped']:7.2f}  {verdict}")

    fig, ax = plt.subplots(figsize=(8, 4.5))          # 16:9, the portfolio card's shape
    for r in rows:
        chosen = r["prop"] == CHOSEN
        colour = "C0" if chosen else "0.55"
        marker = "o" if r["in_range"] else "s"
        ax.scatter(r["tw_capped"], r["hover_min"], color=colour, marker=marker, s=60 if chosen else 45)
        label = r["prop"] + (" (chosen)" if chosen else "")
        ax.annotate(label, (r["tw_capped"], r["hover_min"]), textcoords="offset points",
                    xytext=(8, 4) if chosen else (6, 4),
                    fontsize=9 if chosen else 8, color=colour)
    ax.margins(y=0.08)
    ax.set_xlim(right=max(r["tw_capped"] for r in rows) + 0.2)    # room for the labels
    ax.axvline(2.0, color="C3", lw=1, ls="--")
    ax.text(2.0, ax.get_ylim()[0], " thrust-to-weight 2", color="C3", fontsize=8, va="bottom")
    ax.set(xlabel="Thrust-to-weight, throttle capped at the motor's 18 A", ylabel="Hover time (min)",
           title=f"APC multirotor propellers on the MN3508, {MASS_KG:.2f} kg drone, 4S {BATTERY.capacity_mah:.0f} mAh")
    ax.grid(alpha=0.3)
    fig.text(0.01, 0.01, "Blue: chosen. Squares: outside the 13-15 inch range, shown for context.", fontsize=7)
    fig.tight_layout()
    fig.savefig(HERE / "plots" / "candidates.png", dpi=130)
    plt.close(fig)
    return rows


def mount_check(prop: str, throttle: float = 1.0) -> dict:
    blade = load_pe0(HERE / "data" / "apc" / f"{prop}-PERF.PE0")
    full = operating_point(MN3508, BATTERY.voltage, blade, throttle)
    top_n = full["thrust_n"]
    # the FEA is linear: stress scales with load, so the safety factor scales inversely
    sf_thrust = MOUNT_THRUST_SF * MOUNT_THRUST_N / (2 * top_n)        # same x2 margin as project B
    landing_n = MASS_KG * 4 * G / 4
    sf_landing = MOUNT_LANDING_SF * MOUNT_LANDING_N / landing_n
    return {"top_n": top_n, "design_n": 2 * top_n, "current_a": full["current_a"], "tw": 4 * top_n / (MASS_KG * G), "sf_thrust": sf_thrust,
            "landing_n": landing_n, "sf_landing": sf_landing}


def tmotor_check() -> list[tuple]:
    """APC 14 x 4.7 SF (nearest APC to T-Motor's 14 x 4.8) at T-Motor's measured RPMs."""
    blade = load_pe0(HERE / "data" / "apc" / "14x47SF-PERF.PE0")
    from prop.bem import solve
    out = []
    for rpm, g in zip(TMOTOR["rpm"], TMOTOR["thrust_g"]):
        out.append((rpm, g, solve(blade, rpm).thrust_n / G * 1000))
    return out


if __name__ == "__main__":
    import sys
    main()
    pick, cap = (sys.argv[1], 1.0) if len(sys.argv) > 1 else (CHOSEN, THROTTLE_CAP)
    m = mount_check(pick, cap)
    print(f"\n{pick} at {cap:.0%} throttle: {m['top_n']:.1f} N ({m['top_n'] / G:.2f} kgf) per motor, "
          f"{m['current_a']:.1f} A, thrust-to-weight {m['tw']:.2f}.")
    print(f"  Mount, thrust x2 = {m['design_n']:.1f} N (project B used {MOUNT_THRUST_N} N) "
          f"-> safety factor {m['sf_thrust']:.1f} (was {MOUNT_THRUST_SF}).")
    print(f"  Mount, landing at 4 g = {m['landing_n']:.1f} N (was {MOUNT_LANDING_N} N) "
          f"-> safety factor {m['sf_landing']:.1f} (was {MOUNT_LANDING_SF}).")
    print("\nT-Motor cross-check (rough: APC 14 x 4.7 SF modelled, T-Motor 14 x 4.8 carbon measured)")
    for rpm, g, model in tmotor_check():
        print(f"  {rpm} rpm: measured {g} g, model {model:.0f} g ({100 * (model / g - 1):+.0f}%)")
