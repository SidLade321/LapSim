# Lap Time Simulator (MATLAB)

A quasi-steady-state lap time simulator for an electric Formula Student car, built in MATLAB from first principles with no toolboxes.

It builds on my [TwoTrackModel](https://github.com/SidLade321/TwoTrackModel): it uses the same parameters, the same quasi-static load transfer and the same load-sensitive tyre model, so results from the two can be compared directly.

## Why build it on the two-track model?
A point-mass lap sim treats the car as one tyre with a fixed friction coefficient. That can't show *why* a setup change is worth lap time. Building on the two-track model means the lap sim inherits lateral load transfer and tyre load sensitivity, so changes like the roll stiffness split or CoG height show up in lap time through the right mechanism.

## Status
| Stage | Description | Status |
|---|---|---|
| 1 | Electric powertrain (`driveForce.m`) and combined-slip feasibility per tyre (`carState.m`) | Done |
| 2 | GGV envelope (`ggv.m`), checked against the two-track model's steady-state limit | Done |
| 3 | Track models as curvature against distance: skidpad, 75 m acceleration, endurance-style layout | Next |
| 4 | Quasi-steady-state solver: forward/backward pass through the GGV | Not started |
| 5 | Sanity check against published Formula Student Germany skidpad and acceleration times | Not started |
| 6 | Sensitivity study: lap time per kg, per unit of C_L·A, per mm of CoG height, per % front roll stiffness | Not started |

## Findings by stage

All results use placeholder parameters, so the **trends and mechanisms** are the findings. The exact numbers will change once real car data goes in.

### Stage 1: Powertrain and combined slip
- **Question:** What limits straight-line acceleration at each speed, and how does cornering reduce the grip left for driving and braking?
- **What we did:** Modelled the motor as a torque limit, then the 80 kW Formula Student power limit, then a top speed set by max motor rpm. Added a friction ellipse to each tyre, so longitudinal and lateral force share the same grip.
- **Finding:** Up to about **74 km/h the car is traction-limited**: the rear tyres can transmit about 3,000 N from rest (1.09 g), less than the 3,600 N the motor can supply, so peak motor torque is never used. Above that the **80 kW limit** takes over. Top speed (141 km/h) is set by **motor rpm, not drag**: with this gearing the drag-limited top speed would be 163 km/h.
- **Finding:** The differential matters. Accelerating at 12 m/s with 1 g of lateral, an **open diff** allows 0.56 g of acceleration and an **ideal torque split** allows 0.90 g. The open diff sends equal force to both rears, so the unloaded inside rear runs out of grip first. This is why FS teams run limited-slip diffs.

![Powertrain limits](powertrain.png)

### Stage 2: GGV envelope
- **Question:** How much acceleration and braking can the car hold at each combination of speed and lateral g?
- **What we did:** For 14 speeds from 18 to 135 km/h, found the max lateral g at constant speed, then at 25 lateral g values found the max acceleration and braking that keep every tyre inside its friction ellipse.
- **Finding:** Downforce grows the envelope with speed: max lateral rises from 1.49 g at 18 km/h to 2.11 g at 135 km/h, and max braking from 1.37 g to 2.75 g. Max acceleration does the opposite above 74 km/h, as the 80 kW limit takes over.
- **Problem found:** At low speed the car can brake *less* hard (1.37 g) than it can corner (1.49 g). The placeholder brake balance (65 % front) is too far rearward: under 1.4 g of braking about 74 % of the load is on the front axle, so the rears lock first. A quick sweep at 10 m/s puts the best fixed balance near **75 % front (1.62 g)**, matching that load split. Brake balance is now a lever for the Stage 6 sensitivity study.

![g-g diagram](gg_diagram.png)
![Limits against speed](ggv_limits.png)

#### Check against the two-track model
The GGV's pure lateral limit should agree with the two-track model's steady-state cornering limit. They model different things, so a small gap is expected:
- The **two-track model** solves real slip angles with Ackermann geometry, but has **no combined slip** (the drive force against drag costs no lateral grip).
- The **GGV** has **combined slip**, but assumes both tyres on an axle reach their peak grip at the same time.

Running the GGV with combined slip switched off separates the two effects:

| Radius | Limit speed | Two-track | GGV | GGV, no combined slip |
|---|---|---|---|---|
| 9.1 m (skidpad) | 11.5 m/s | 1.477 g | 1.559 g (+5.5 %) | 1.575 g (+6.6 %) |
| 20 m | 18.4 m/s | 1.716 g | 1.674 g (−2.5 %) | 1.726 g (+0.6 %) |
| 40 m | 27.9 m/s | 1.977 g | 1.879 g (−4.9 %) | 2.011 g (+1.7 %) |

- **With combined slip off, the GGV sits 0.6–6.6 % above the two-track model at every radius**, as expected for a method that assumes every tyre peaks at once. The gap is largest on the tight skidpad radius, where Ackermann makes the inner and outer front tyres run very different slip angles, so they can't both be at their peak.
- **Combined slip pulls the GGV down as speed rises**, because the rear tyres spend more of their grip pushing against drag (and the open diff splits that force equally). The two-track model can't see this.
- The two models agree to within ±5.5 %, and each gap has a known cause. The GGV is fit for lap simulation, with one limit: the GGV has no slip-angle detail, so **setup changes whose effect comes through Ackermann or slip angles are better judged with the two-track model**. The two-track model puts the best roll stiffness split at 40 % front, but the GGV method doesn't capture the mechanism behind that.

## Usage
```matlab
test_carState     % checks on force balance, brake split, grip limits, open vs ideal diff
test_powertrain   % motor vs traction vs resistance against speed, top speed
test_ggv          % builds the GGV, plots it, compares with the two-track model
```
`test_ggv` looks for the TwoTrackModel repo in a folder next to this one (`../TwoTrackModel`). If it isn't there, the comparison is skipped.

## Parameters and assumptions

> **All parameters are placeholder estimates for a typical electric Formula Student car. None are measured values from the Southampton car.** Every value lives in `params.m`. The vehicle, aero and lateral tyre values are identical to the TwoTrackModel repo; see its README for their basis.

### Added for the lap sim
| Parameter | Value | Basis |
|---|---|---|
| Max power, `pt.Pmax` | 80 kW | Formula Student rules limit, measured at the accumulator |
| Drivetrain efficiency, `pt.eta` | 0.90 | Estimate, accumulator to wheel |
| Peak motor torque, `pt.Tmax` | 230 Nm | Typical FS motor |
| Max motor speed, `pt.nmax` | 6,500 rpm | Typical FS motor |
| Reduction ratio, `pt.ratio` | 4.0 | Estimate, single fixed reduction |
| Tyre rolling radius, `pt.rw` | 0.23 m | 10-inch wheel |
| Differential, `pt.diff` | open | Conservative; `'ideal'` gives the upper bound |
| Front brake balance, `brake.balF` | 0.65 | Estimate (Stage 2 suggests ~0.75 is better) |
| Longitudinal/lateral grip ratio, `tyre.muxRatio` | 1.0 | Friction circle; not fitted to data |
| Rolling resistance, `Crr` | 0.015 | Typical racing tyre |

### Modelling assumptions
- **Quasi-static:** at each instant the car is treated as if in steady state, so each tyre's force follows directly from ax and ay. No transient yaw or roll dynamics.
- **Lateral force between axles** from yaw moment balance (front carries m·a_y·b/L); **left/right** in proportion to each tyre's peak grip.
- **Friction ellipse per tyre:** (F_x/D_x)² + (F_y/D_y)² ≤ 1.
- **Rear-wheel drive, single motor**, open diff by default. No regenerative braking, no traction control model.
- **Fixed brake balance**, equal left/right.
- Load transfer, aero and tyre load sensitivity as in the TwoTrackModel repo. SI units throughout.

## Next
- **Stage 3:** track models (skidpad, 75 m acceleration, an endurance-style layout) as curvature against distance.
- Confirm the real powertrain, diff type and brake balance with the team.
- Replace placeholder parameters with measured car data.
