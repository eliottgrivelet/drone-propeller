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
