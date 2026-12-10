"""Plot: lift and drag of the outer blade section (APC12 = NACA 4412, 10% thick), both methods."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from prop.airfoil import polar_neuralfoil, polar_simple, section_coords

xy = section_coords(1.0, 0.10)
a = np.radians(np.linspace(-10, 25, 141))
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10, 4))
for re, ls in ((5e4, "-"), (1.5e5, "--")):
    cl, cd = polar_neuralfoil(xy, a, np.full_like(a, re))
    ax1.plot(np.degrees(a), cl, ls, color="C0", label=f"NeuralFoil, Re {re:,.0f}")
    ax2.plot(cd, cl, ls, color="C0", label=f"NeuralFoil, Re {re:,.0f}")
cl, cd = polar_simple(xy, a, np.full_like(a, 1e5))
ax1.plot(np.degrees(a), cl, color="C3", label="Textbook line")
ax2.plot(cd, cl, color="C3", label="Textbook line")
ax1.set(xlabel="Angle of attack (deg)", ylabel="Lift coefficient cl", title="Lift")
ax2.set(xlabel="Drag coefficient cd", ylabel="Lift coefficient cl", title="Drag polar", xlim=(0, 0.12))
for ax in (ax1, ax2):
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
fig.suptitle("Outer blade section: APC12 (NACA 4412) scaled to 10% thick")
fig.tight_layout()
fig.savefig("plots/airfoil.png", dpi=130)
for re in (5e4, 1.5e5):
    for deg in (0, 4, 8):
        cl, cd = polar_neuralfoil(xy, np.radians([deg]), np.array([re]))
        print(f"Re {re:,.0f}  alpha {deg}: cl {cl[0]:.3f} cd {cd[0]:.4f} L/D {cl[0]/cd[0]:.0f}")
    cl, cd = polar_neuralfoil(xy, a, np.full_like(a, re))
    i = np.argmax(cl); j = np.argmax(cl / cd)
    print(f"  max cl {cl[i]:.2f} at {np.degrees(a[i]):.1f} deg, best L/D {cl[j]/cd[j]:.0f} at {np.degrees(a[j]):.1f} deg")
