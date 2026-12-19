# Drone propeller

![Model against UIUC's wind-tunnel measurements, APC 14 × 7 propeller](plots/static_14x7.png)

Choosing a propeller for a 3.3 kg quadcopter, using a model of how a propeller makes thrust that I checked against wind-tunnel measurements first.

There's a shorter write-up with the main figures on my portfolio: https://portfolio.eliott-grivelet.workers.dev/projects/drone-propeller/

The drone is the one my [motor mount project](https://github.com/eliottgrivelet/drone-motor-mount) was designed for: four T-Motor MN3508 KV580 motors on a 4-cell battery. I needed a propeller big enough to hover efficiently for a long time, but small enough that the motor doesn't overheat and the drone still has spare thrust. The answer is the APC 14 × 5.5 MR with an 8,000 mAh battery and the throttle capped at 98%. That gives about 18.6 minutes of hover and a thrust-to-weight ratio of 2.04, and the mount keeps a safety factor of 11.

The calculations are in [calcs.md](calcs.md), and [calcs.py](calcs.py) reruns the model and rechecks every number.

## How the model works

A propeller blade is a wing that goes round in circles. The model ([prop/bem.py](prop/bem.py)) cuts each blade into 40 thin slices. For each slice it works out how fast the air is coming at it and at what angle, looks up how much lift and drag that airfoil makes at that angle, and adds up the thrust and torque from every slice. The tricky part is that the propeller speeds up the air going through it, which changes the angle every slice sees, so the slice and the airflow have to be solved together (blade element momentum theory).

APC publishes the chord, twist and airfoil at every station of its propellers, so the blade shapes come from the manufacturer's own files ([prop/geometry.py](prop/geometry.py)). The lift and drag of each slice come from NeuralFoil, a neural network trained on the XFoil airfoil code, at that slice's own Reynolds number ([prop/airfoil.py](prop/airfoil.py)). A simple textbook line (lift slope 2π, drag growing with lift squared) runs alongside for comparison. The motor is the three standard DC motor equations with T-Motor's published resistance and idle current, checked against T-Motor's own test table ([prop/motor.py](prop/motor.py)).

## Does it match real propellers?

I ran the model against the University of Illinois (UIUC) propeller database, which has wind-tunnel measurements of APC propellers. For the three APC Thin Electric propellers closest in size (12 × 6, 14 × 7, 16 × 8), from 3,000 rpm up:

| Propeller | Thrust error (mean) | Power error (mean) |
|---|---|---|
| 12 × 6 | −15.8% | −6.5% |
| 14 × 7 | −12.1% | −6.9% |
| 16 × 8 | −9.9% | −5.5% |

Power is within 7%, and in forward flight the efficiency curves follow the measurements closely (see [plots/](plots/)). Thrust is 10 to 16% low, more at low RPM, which misses my 10% target for two of the three propellers. The figure of merit (how close the propeller gets to an ideal one) comes out at 0.72 against a measured 0.79, which points at the airfoil data: in the model, the small, slow blade sections lose too much lift to drag at low Reynolds number. Real spinning blades keep the air attached better than a 2D airfoil does.

I didn't tune anything to close the gap. The error has the same sign and size on every propeller, so it doesn't change which one comes out best, and it makes the hover times cautious. Section 4 of [calcs.md](calcs.md) has the full reasoning.

## Picking the propeller

![Hover time against thrust-to-weight for each APC multirotor propeller](plots/candidates.png)

| Propeller | Hover time (min) | Thrust-to-weight (at the motor's 18 A) |
|---|---|---|
| 13 × 4.5 MR | 17.4 | 1.55 |
| 13 × 5.5 MR | 17.6 | 1.76 |
| **14 × 5.5 MR** | **18.6** | **2.04** |
| 15 × 5.5 MR | 19.3 | 1.94 |

Bigger propellers hover more efficiently, but they need more current at full throttle. Above 14 inches the motor reaches its 18 A rating before the drone has twice its weight in thrust, and below 14 inches the propeller can't make that much thrust at all. The 14 × 5.5 is the only one that does both, with the throttle capped at 98% so the motor never draws more than 18 A.

For the battery, each extra 1,000 mAh adds about 0.1 kg for the drone to lift. 8,000 mAh got most of the gain while keeping thrust-to-weight above 2. A 10,000 mAh pack would add 3 minutes and leave no margin.

Project B's mount was checked at 35.3 N of thrust and a 29.4 N landing. With this propeller the thrust load drops to 32.9 N and the heavier drone's landing load rises to 32.3 N, so the safety factors become 11.0 and 11.7. The mount doesn't need changing.

## Running it

```
uv run fetch_data.py   # downloads APC's geometry files (UIUC data is already in data/)
uv run validate.py     # model against UIUC, writes the plots
uv run choose.py       # ranks the propellers and checks the mount
uv run calcs.py        # reruns everything and checks every number in calcs.md
uv run pytest          # 27 tests
```

## Limitations

- The model only covers hover and straight-up flight, where the air comes straight at the propeller. Forward flight, with the air coming in sideways, isn't modelled.
- Each propeller is modelled alone: no ground effect, no airflow from the neighbouring propellers, and no blockage from the arms and body underneath. These usually cost a real quadcopter a few percent of thrust.
- The propellers are APC's, because APC publishes its blade geometry and T-Motor doesn't. The cross-check against T-Motor's own test (section 6 of calcs.md) can only be rough because the blades differ.
- Thrust is underpredicted by 10 to 16% (above), so the hover times are likely short by about that much.
- Beyond ±20° angle of attack, NeuralFoil's data is blended into flat-plate values. No slice gets near that in hover, but the inner sections do in a fast climb.
- The battery voltage is held at 3.7 V per cell. A real pack sags from 4.2 V full to about 3.5 V empty, so the drone has more spare thrust at the start of a flight and less at the end.
- Full throttle is set to the 12.2 V the motor actually saw in T-Motor's test, not the battery's 14.8 V. A different speed controller would lose more or less than that.

## What's next

Build the drone: four project B mounts, four MN3508s, APC 14 × 5.5 MR propellers and a 4S 8,000 mAh pack. Then measure the hover current and see how close 18.6 minutes was.
