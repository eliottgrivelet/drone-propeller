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

## 4. Validation against the UIUC measurements

`uv run validate.py` runs the model at every RPM UIUC tested and compares. Errors are the model minus the measurement, as a percentage of the measurement, from 3,000 rpm up (the drone's range):

| Propeller | Airfoil data | Thrust (CT) mean | Thrust worst | Power (CP) mean | Power worst |
|---|---|---|---|---|---|
| 12 × 6 | NeuralFoil | −15.8% | −29.5% | −6.5% | −8.7% |
| 12 × 6 | textbook | −9.3% | −12.0% | −2.0% | −5.2% |
| 14 × 7 | NeuralFoil | −12.1% | −21.7% | −6.9% | −12.0% |
| 14 × 7 | textbook | −10.4% | −14.2% | −3.1% | −7.9% |
| 16 × 8 | NeuralFoil | −9.9% | −13.0% | −5.5% | −12.6% |
| 16 × 8 | textbook | −10.8% | −15.6% | −0.6% | −6.9% |

![Model against UIUC, APC 14 × 7 in hover](plots/static_14x7.png)

![Model against UIUC, APC 14 × 7 in the wind tunnel](plots/run_14x7.png)

Plots for the other two are in [plots/](plots/).

**What matches.** Power is within about 7% with NeuralFoil. In forward flight (the wind-tunnel runs) the efficiency follows the measurements within a few percent up to J ≈ 0.4 for all three propellers, and the shape of every curve is right. Peak efficiency at about 5,000 rpm:

| | 12 × 6 | 14 × 7 | 16 × 8 |
|---|---|---|---|
| Measured (highest point tested) | 0.70 | 0.72 | 0.77 |
| Model, NeuralFoil | 0.63 | 0.68 | 0.73 |

**What doesn't.** Thrust is low by 10–16% on average, more at low RPM, so the target of "within about 10%" is met for power and for the 16 × 8, not for the thrust of the 12 × 6 and 14 × 7.

**Why, as far as the data shows:**

1. **The model loses too much to drag.** A propeller's hover quality is its figure of merit, the ideal power over the real power. For the 14 × 7 at 4,950 rpm, UIUC measured 0.79; the model gives 0.72. Shifting every blade angle up by 1.5° brings the thrust within 2% but overshoots the power by 7%, so the blade angle data is not the problem: the airfoil sections are making less lift for their drag than they really do.
2. **Low Reynolds number on a spinning blade.** The thrust gap grows as the RPM falls and the Reynolds number drops below about 40,000, where NeuralFoil predicts a large laminar separation bubble (section 2). On a real rotating blade, the air in the boundary layer is flung outwards and pressed against the surface, which delays separation (rotational augmentation). The air coming into a propeller is also disturbed, which trips the boundary layer sooner. A 2D airfoil model sees neither.
3. **Disturbed air alone doesn't explain it.** NeuralFoil's n_crit setting stands for how disturbed the incoming air is (9 = a quiet wind tunnel). Lowering it changes the 14 × 7's mean thrust error only from −12.1% (n_crit 9) to −10.2% (n_crit 7), −10.7% (5) and −12.3% (3). The model keeps n_crit 9, the standard value. Picking whichever value matched best would be fitting the data, which this study doesn't do.
4. **The textbook line does about as well on thrust, for the wrong reason.** It ignores the Reynolds number, so it doesn't lose lift at low RPM. But it predicts a zero-thrust speed about 10% too high and a peak efficiency the measurements don't reach. The NeuralFoil model gets the trends right and stays the main model.

**What this means for choosing a propeller.** The error has the same sign and about the same size on all three propellers, so ranking propellers with the model is fair: they are all judged the same way. In absolute terms the model is cautious: it needs more RPM, and so more power, to make a given thrust. Hover times in section 6 will be on the short side, and their likely size of error is stated there.

## 5. Motor and battery

**The motor.** A brushless motor at steady speed comes down to three equations. Its back-EMF (the voltage it generates by spinning) is rpm / KV. The current is the voltage left over, divided by the winding resistance: I = (V − rpm/KV) / R. Its torque is Kt·(I − I₀), where Kt = 60 / (2π·KV) and I₀ is the current it draws spinning with nothing on it. For the MN3508 KV580, T-Motor gives R = 110 mΩ, I₀ = 0.4 A, and limits of 18 A and 400 W for 180 seconds. Motor and propeller settle at the RPM where the motor's torque equals the propeller's.

**The speed controller.** It lowers the motor's voltage by switching the battery on and off very fast, and passes power through: at half voltage the battery supplies about half the motor's current. Hover time depends on the battery current, so the model works it out as electrical power ÷ battery voltage.

**Checked against T-Motor's own measurements** (MN3508 KV580 on 4S, T-Motor 14 × 4.8 carbon propeller):

- At 50% throttle T-Motor measured 3,800 rpm on 3.7 A from the battery. At 7.4 V the motor carries 7.4 A, and the motor equations give 580 × (7.4 − 7.4 × 0.110) = **3,820 rpm**. That agrees within 1%.
- At 100% throttle it measured 6,100 rpm on 15.2 A. The equations would give 7,600 rpm at the full 14.8 V. Working backwards, the motor only saw 6,100/580 + 15.2 × 0.110 = **12.2 V**. The other 2.6 V was lost in the speed controller, wiring and supply. The model takes full throttle as 12.2 V (82% of the battery). That number describes the drive and comes from T-Motor's measurement of this motor; no propeller result is fitted to it.

**The battery.** 4S lithium-polymer, 3.7 V per cell (14.8 V). Mass from a typical pack's 150 Wh/kg: 0.49 kg for 5,000 mAh. Hover time uses 80% of the capacity, the usual limit to protect the cells: time = 0.8 × capacity ÷ total current. Project B's 3.0 kg drone includes a 5,000 mAh pack, so the drone without its battery is 2.51 kg, and a different pack changes the weight by its own mass.

**Hover time against battery size** (APC 14 × 5.5 MR):

| Pack (mAh) | Pack (kg) | Drone (kg) | Hover rpm | Battery current, total (A) | g/W | Hover time (min) | Thrust-to-weight |
|---|---|---|---|---|---|---|---|
| 4,000 | 0.39 | 2.90 | 3,927 | 17.3 | 11.4 | 11.1 | 2.40 |
| 5,000 | 0.49 | 3.00 | 3,987 | 18.1 | 11.2 | 13.3 | 2.32 |
| 6,000 | 0.59 | 3.10 | 4,046 | 18.9 | 11.1 | 15.2 | 2.25 |
| 8,000 | 0.79 | 3.30 | 4,162 | 20.7 | 10.8 | 18.6 | 2.11 |
| 10,000 | 0.99 | 3.49 | 4,274 | 22.4 | 10.5 | 21.4 | 2.00 |
| 12,000 | 1.18 | 3.69 | 4,384 | 24.3 | 10.3 | 23.8 | 1.89 |

Each extra 1,000 mAh buys less time than the one before, because the drone has to lift it. Above 10,000 mAh the thrust-to-weight falls below 2.

**Decision 3: battery.** Eliott chose **8,000 mAh** (2026-12-10): 18.6 minutes, most of the gain from a bigger pack, and a thrust-to-weight of 2.11, still clear of 2. The drone is then 3.30 kg. That is 10% over the 3.0 kg project B's mount was sized for. Its landing load becomes 3.30 × 4 × 9.81 / 4 = 32.4 N instead of 29.4 N, which section 6 checks.

## 6. Choosing the propeller

`uv run choose.py` runs every APC multirotor (MR) propeller from 12 to 16 inches on the MN3508 with the 8,000 mAh pack (3.30 kg drone, 0.824 kgf per motor to hover). The design's range is 13 to 15 inches; 12 and 16 are there to show the trend. Two rules: the motor must stay within its 18 A / 400 W rating, and the thrust-to-weight must be at least 2 (enough spare thrust to climb, fight wind and stay controllable).

| Propeller | Hover rpm | g/W in hover | Hover time (min) | Full throttle: thrust (kgf), current (A) | Throttle cap for 18 A | Thrust-to-weight at the cap |
|---|---|---|---|---|---|---|
| 12 × 4.5 | 5,621 | 9.6 | 16.6 | 1.09, 10.5 | none needed | 1.33 |
| 12 × 5.5 | 5,149 | 9.7 | 16.7 | 1.25, 12.7 | none needed | 1.52 |
| 13 × 4.5 | 5,146 | 10.1 | 17.4 | 1.28, 12.4 | none needed | 1.55 |
| 13 × 5.5 | 4,711 | 10.2 | 17.6 | 1.45, 14.9 | none needed | 1.76 |
| **14 × 5.5** | **4,162** | **10.8** | **18.6** | **1.74, 18.5** | **98%** | **2.04** |
| 15 × 5.5 | 3,723 | 11.2 | 19.3 | 2.03, 22.5 | 88% | 1.94 |
| 16 × 5.5 | 3,387 | 11.6 | 20.1 | 2.28, 25.9 | 80% | 1.87 |

![Hover time against thrust-to-weight](plots/candidates.png)

A bigger propeller moves more air more slowly, which costs less power for the same thrust, so hover time rises with diameter. But the bigger the propeller, the more current the motor needs at full throttle. Past 14 inches the motor hits its 18 A rating before the propeller can make twice the drone's weight. The 13-inch propellers stay within the current limit but can't reach twice the weight at all.

**Decision 4: propeller.** Eliott chose the **APC 14 × 5.5 MR with the throttle capped at 98%** in the flight controller (2026-12-10). At the cap the motor draws 17.9 A, each propeller makes 1.68 kgf, and the thrust-to-weight is 2.04, with 18.6 minutes of hover. Without the cap it would draw 18.5 A at full throttle, 3% over the 180-second rating. That would probably be fine in the short bursts full throttle is used for, but the cap costs almost nothing.

**Mount check (project B).** The mount was analysed for 35.3 N of thrust (1.8 kgf × 2) and a 29.4 N landing (3.0 kg at 4 g on four arms). The analysis is linear, so stress is proportional to load and the safety factor scales the other way:

- Thrust: 1.68 kgf × 9.81 × 2 = 32.9 N, so the safety factor is 10.3 × 35.3 / 32.9 = **11.0** (was 10.3).
- Landing: 3.30 × 9.81 × 4 / 4 = 32.3 N, so the safety factor is 12.9 × 29.4 / 32.3 = **11.7** (was 12.9).

The mount needs no changes.

**Cross-check against T-Motor's test (rough).** T-Motor measured this motor with its own 14 × 4.8 carbon propeller. APC makes no 14 × 4.8, so the nearest is the 14 × 4.7 SF ("slow flyer"), run at T-Motor's measured speeds:

| rpm | T-Motor measured (g) | Model, APC 14 × 4.7 SF (g) |
|---|---|---|
| 3,800 | 600 | 768 (+28%) |
| 4,900 | 1,150 | 1,326 (+15%) |
| 6,100 | 1,520 | 2,115 (+39%) |

The model makes more thrust here, the opposite of its error against UIUC. That isn't a contradiction: the two propellers are different shapes. The APC slow-flyer blade is much wider than a carbon multirotor blade, and blade width (chord) sets thrust at a given RPM almost in proportion. Without T-Motor's blade geometry this can't be a validation. It only shows the numbers are in the right range, and it's why the choice relies on the UIUC validation and APC's measured geometry instead.

**How far to trust these numbers.** Against UIUC the model's thrust was 10–16% low at a given RPM. That makes the hover RPM, current and hover time pessimistic, and the top thrust low. The real 18.6 minutes is probably closer to 20, and the thrust-to-weight a little over 2.04. All the propellers carry the same bias, so their order doesn't change. `uv run calcs.py` reruns every number in sections 4–6 and stops if one has changed.
