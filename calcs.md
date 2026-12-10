# Drone propeller study: calculations

Each section is one step of the study. `uv run calcs.py` reruns every number in it.

## 1. The drone, and the data

**The drone.** This study picks the propeller for the quadcopter that would carry the [motor mount from project B](https://github.com/eliottgrivelet/drone-motor-mount): a T-Motor MN3508 KV580 on a 4-cell lithium-polymer battery, about 3.0 kg all-up with a 5,000 mAh pack. In hover each of the four motors carries 3.0 / 4 = **0.75 kgf**. At full throttle the drone should have at least twice its weight in thrust, which is what the mount was designed for (1.8 kgf × 2 = 35.3 N on each mount).

**The model needs the blade's shape.** A propeller model works section by section along the blade, so it needs the chord (width), blade angle and airfoil at every radius. APC publishes this for every propeller it makes ("PE0" files). Each lists about 50 stations from hub to tip. The blades start as an Eppler E63 airfoil near the hub and blend into APC's own APC12 section (the same as a NACA 4412) further out, scaled to the thickness given at each station.

**Checking the blade angle.** A propeller's pitch is how far it would advance in one turn if it screwed through the air like a bolt: pitch = 2πr·tan β at radius r. For the APC 14 × 7, the file gives β = 12.57° at r = 5.0 in, so pitch = 2π × 5.0 × tan 12.57° = 6.97 in. That matches the 7 in the name, which confirms the angle column is read correctly.

**The hub.** Sections inside 15% of the radius are left out. That part of the blade is the thick root and hub, which makes almost no thrust and is not an airfoil.

**The measurements.** The University of Illinois (UIUC) tested many APC propellers on a thrust stand, both standing still (static, like hover) over a range of RPM and in a wind tunnel over a range of airspeeds. Their volume 4 covers APC Thin Electric propellers from 12 to 21 inches.

**Decision 1: which propellers to test the model on.** Eliott picked the **12 × 6, 14 × 7 and 16 × 8** (2026-12-10). They span 12 to 16 inches around the drone's 14 inches, and all have a pitch half their diameter, close to multirotor propellers. Since the pitch ratio is the same, any trend in the model's error points to size (and the Reynolds number that comes with it), not pitch.

Sources are listed in [data/SOURCES.md](data/SOURCES.md).

## 2. Lift and drag of each blade section

Each blade section is a small wing. To know its force, the model needs the section's **lift coefficient** cl and **drag coefficient** cd at whatever angle the air meets it (the angle of attack, α). Both also depend on the **Reynolds number**, Re = ρWc/μ, the ratio of the air's momentum to its stickiness at that section (W is the air speed the section sees, c its chord). On a 14-inch propeller at hover speeds, Re runs from about 30,000 near the hub to about 150,000 near the tip. That is low: full-size aircraft wings work at millions, and small wings at low Re behave quite differently.

**The section's shape.** Each station's airfoil is built from APC's description: the E63 and APC12 (NACA 4412) shapes blended in the proportion the file gives for that radius, then thickened or thinned to the station's thickness ratio, keeping the camber line.

**Two ways to get cl and cd:**

| | Textbook line | NeuralFoil |
|---|---|---|
| Lift | cl = 2π(α − α₀), α₀ = −4° for a NACA 4412, capped at 1.2 | trained on tens of millions of XFoil runs, so it follows the real shape and Reynolds number |
| Drag | cd = 0.012 + 0.02·cl² | from the same model |
| Reynolds number | ignored | included |

Past ±20° both are blended into flat-plate values (cl = sin 2α, cd = 2 sin²α + 0.02), fully flat plate by ±30°. NeuralFoil is trained on attached and mildly stalled flow, and a deeply stalled section behaves much like a flat plate. Only the sections near the hub get there, and only at low RPM.

![Lift and drag of the outer section](plots/airfoil.png)

NeuralFoil on the outer section (APC12, 10% thick):

| | Re 50,000 | Re 150,000 |
|---|---|---|
| cl at α = 4° | 0.61 | 0.90 |
| cd at α = 4° | 0.045 | 0.014 |
| Best lift/drag | 33 at 9.5° | 73 at 7.5° |
| Max cl | 1.34 at 11.8° | 1.40 at 13.5° |

At Re 50,000 the drag is about three times higher. That is the laminar separation bubble: at low Reynolds number the smooth (laminar) boundary layer peels off the upper surface before turning turbulent and reattaching, and the bubble it leaves costs drag and lift. The textbook line can't show this, which is why it is expected to overpredict thrust and underpredict power near the hub and at low RPM. Section 4 measures how much.

**Speed.** NeuralFoil is fast, but the solver asks for cl and cd thousands of times per answer. So each section's values are worked out once on a grid (−30° to 30° every 1°, Re from 10,000 to 600,000 on nine log-spaced steps) and interpolated. A test checks the grid against a direct NeuralFoil call: within 0.03 in cl and 8% in cd.

## 3. The propeller model: blade element momentum

The model treats the propeller two ways at once, and finds the answer where they agree.

**Blade element view.** Each section is a small wing moving in a circle. The air reaches it from an angle φ (the inflow angle): partly from ahead (the flight speed V plus the extra speed v the propeller adds to the air) and partly from the side (the blade's own speed Ωr, less the swirl u it leaves in the air). The section meets the air at α = β − φ, makes lift and drag from section 2, and those resolve into thrust and torque:

- dT = ½ρW²·B·c·(cl cos φ − cd sin φ)·dr
- dQ = ½ρW²·B·c·(cl sin φ + cd cos φ)·r·dr

where W is the total air speed at the section, B the number of blades and c the chord.

**Momentum view.** The same thrust has to come from pushing the air in that ring (area 2πr·dr) backwards: dT = 4πr·ρ(V + v)·v·F·dr, and the torque from swirling it: dQ = 4πr³ρ(V + v)(u/r)·F·dr.

**Tip loss.** F is Prandtl's tip-loss factor, F = (2/π)·acos(exp(−B(R − r)/(2r sin φ))). Near the tip, air leaks round from the high-pressure side to the low-pressure side, so the outer rings do less work than momentum theory alone says. F is 1 over most of the blade and drops to 0 at the tip.

**Solving.** Setting the two thrusts equal and the two torques equal leaves one unknown per section, φ, and one equation:

> V cos φ − (1 − k)·Ωr·(1 − a′)·sin φ = 0, with k = σCx / (4F sin²φ), a′ = k′/(1 + k′), k′ = σCy / (4F sin φ cos φ), σ = Bc/(2πr)

This form works for hover too (V = 0, where the answer is k = 1). For each section the code scans φ from 0 to 90° for a sign change, then closes in on the root with Brent's method. The Reynolds number each section sees depends on W, which depends on the answer, so it is updated inside the solve.

**Checks the tests make.** Zero rpm gives zero thrust. Hover thrust grows close to rpm² (within the Reynolds-number effect, section 4). The model never beats ideal momentum theory: the figure of merit, the ideal power T^1.5/√(2ρA) over the model's power, stays between 0.4 and 0.85. Tip loss lowers thrust. In forward flight the efficiency is between 0 and 1, and far past the zero-thrust speed (a windmilling propeller) the thrust is negative and still finite.

**Decision 2: sections and tip loss.** Sections are spaced closer near the tip, where the load changes fastest. APC 14 × 7 at 5,000 rpm, compared with 160 sections:

| Sections | Thrust (N) | Power (W) | Thrust error | Power error |
|---|---|---|---|---|
| 10 | 11.677 | 112.16 | +0.38% | +0.14% |
| 20 | 11.648 | 112.07 | +0.13% | +0.06% |
| 40 | 11.631 | 112.02 | −0.02% | +0.01% |
| 80 | 11.630 | 112.00 | −0.03% | 0.00% |

Leaving out tip loss gives 11.83 N and 111.3 W: 1.7% more thrust, 0.7% less power. Eliott chose **40 sections with tip loss** (2026-12-10): within 0.02% of the fine answer, under a tenth of a second per solve, and tip loss is a real effect.
