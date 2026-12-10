"""The model against UIUC's measurements for the three test propellers.

    uv run validate.py

Prints the error tables and writes plots/static_<prop>.png and plots/run_<prop>.png."""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from prop.airfoil import neuralfoil_with, polar_neuralfoil, polar_simple
from prop.bem import solve
from prop.geometry import load_pe0
from prop.uiuc import load_run, load_static

HERE = Path(__file__).resolve().parent
PROPS = {"12x6": "12x6E", "14x7": "14x7E", "16x8": "16x8E"}
RHO = 1.225
MIN_RPM = 3000          # the drone's range; below it the props barely load the motor
METHODS = {"NeuralFoil": polar_neuralfoil, "textbook": polar_simple}


def uiuc_files(size: str):
    d = HERE / "data" / "uiuc"
    static = next(d.glob(f"apce_{size}_static_*.txt"))
    runs = sorted(d.glob(f"apce_{size}_*od_*.txt"))
    return static, [r for r in runs if "static" not in r.name]


def static_errors(blade, data, polar):
    """Percent error in CT and CP at each measured RPM."""
    out = []
    for rpm, ct, cp in zip(data["rpm"], data["ct"], data["cp"]):
        r = solve(blade, rpm, polar=polar)
        out.append((rpm, 100 * (r.ct / ct - 1), 100 * (r.cp / cp - 1), r.ct, r.cp))
    return np.array(out)


def run_curve(blade, run, polar):
    n = run["rpm"] / 60
    js = np.linspace(0.05, max(run["j"].max(), 0.8), 30)
    rs = [solve(blade, run["rpm"], v_ms=j * n * blade.diameter_m, polar=polar) for j in js]
    return js, np.array([r.ct for r in rs]), np.array([r.cp for r in rs]), np.array([r.eta for r in rs])


def summary(err, col, rpm_min=MIN_RPM):
    e = err[err[:, 0] >= rpm_min, col]
    return e.mean(), e[np.argmax(np.abs(e))]


def main(sensitivity: bool = True) -> dict:
    results = {}
    print(f"Static (hover), {MIN_RPM} rpm and up: mean and worst error, model vs UIUC")
    print(f"{'prop':6} {'method':11} {'CT mean':>8} {'CT worst':>9} {'CP mean':>8} {'CP worst':>9}")
    for size, apc in PROPS.items():
        blade = load_pe0(HERE / "data" / "apc" / f"{apc}-PERF.PE0")
        sfile, rfiles = uiuc_files(size)
        data = load_static(sfile)
        fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 4))
        a1.plot(data["rpm"], data["ct"], "ko", ms=4, label="UIUC measured")
        a2.plot(data["rpm"], data["cp"], "ko", ms=4, label="UIUC measured")
        for (name, polar), colour in zip(METHODS.items(), ("C0", "C3")):
            err = static_errors(blade, data, polar)
            results[(size, name)] = err
            ctm, ctw = summary(err, 1)
            cpm, cpw = summary(err, 2)
            print(f"{size:6} {name:11} {ctm:+7.1f}% {ctw:+8.1f}% {cpm:+7.1f}% {cpw:+8.1f}%")
            a1.plot(err[:, 0], err[:, 3], "-", color=colour, label=f"Model, {name}")
            a2.plot(err[:, 0], err[:, 4], "-", color=colour, label=f"Model, {name}")
        a1.set(xlabel="RPM", ylabel="Thrust coefficient CT", title="Thrust")
        a2.set(xlabel="RPM", ylabel="Power coefficient CP", title="Power")
        for a in (a1, a2):
            a.grid(alpha=0.3)
            a.legend(fontsize=8)
            a.set_ylim(bottom=0)
        fig.suptitle(f"APC {size} Thin Electric, static (hover)")
        fig.tight_layout()
        fig.savefig(HERE / "plots" / f"static_{size}.png", dpi=130)
        plt.close(fig)

        # wind tunnel: the run nearest 5,000 rpm
        run = load_run(min(rfiles, key=lambda f: abs(load_run(f)["rpm"] - 5000)))
        fig, axs = plt.subplots(1, 3, figsize=(13, 4))
        for ax, key in zip(axs, ("ct", "cp", "eta")):
            ax.plot(run["j"], run[key], "ko", ms=4, label="UIUC measured")
        for (name, polar), colour in zip(METHODS.items(), ("C0", "C3")):
            js, ct, cp, eta = run_curve(blade, run, polar)
            results[(size, name, "run")] = (run, js, ct, cp, eta)
            for ax, y in zip(axs, (ct, cp, eta)):
                ax.plot(js, y, "-", color=colour, label=f"Model, {name}")
        for ax, lab in zip(axs, ("Thrust coefficient CT", "Power coefficient CP", "Efficiency")):
            ax.set(xlabel="Advance ratio J = V / nD", ylabel=lab)
            ax.grid(alpha=0.3)
            ax.legend(fontsize=8)
        axs[0].set_ylim(bottom=0)
        axs[1].set_ylim(bottom=0)
        axs[2].set_ylim(0, 1)
        fig.suptitle(f"APC {size} Thin Electric in the wind tunnel at {run['rpm']:.0f} rpm")
        fig.tight_layout()
        fig.savefig(HERE / "plots" / f"run_{size}.png", dpi=130)
        plt.close(fig)

    print("\nWind tunnel, run nearest 5,000 rpm: peak efficiency and the J where thrust reaches zero")
    for size in PROPS:
        for name in METHODS:
            run, js, ct, cp, eta = results[(size, name, "run")]
            j0 = np.interp(0, ct[::-1], js[::-1])
            j0m = np.interp(0, run["ct"][::-1], run["j"][::-1]) if run["ct"].min() < 0 else float("nan")
            print(f"{size:6} {name:11} peak eta {eta.max():.3f} (measured {run['eta'].max():.3f}), "
                  f"zero thrust at J {j0:.3f} (measured {j0m:.3f})")

    if sensitivity:
        print("\nSensitivity to NeuralFoil's n_crit (not used to fit), 14x7 static, 3000 rpm and up")
        blade = load_pe0(HERE / "data" / "apc" / "14x7E-PERF.PE0")
        data = load_static(uiuc_files("14x7")[0])
        for nc in (9, 7, 5, 3):
            err = static_errors(blade, data, neuralfoil_with(nc))
            results[("14x7", f"ncrit{nc}")] = err
            print(f"n_crit {nc}: CT mean {summary(err, 1)[0]:+.1f}%, CP mean {summary(err, 2)[0]:+.1f}%")
    return results


if __name__ == "__main__":
    main()
