# Lap Time Simulator (MATLAB)

A quasi-steady-state lap time simulator for an electric Formula Student car, built in MATLAB from first principles with no toolboxes.

It builds on my [TwoTrackModel](https://github.com/SidLade321/TwoTrackModel): it uses the same parameters, the same quasi-static load transfer and the same load-sensitive tyre model, so results from the two can be compared directly.

**This is an independent project.** It models a generic electric Formula Student car with placeholder parameters, not any team's car. Without measured car data, it is checked three ways instead: against hand calculations, against my two-track model, and against the real spread of results at Formula Student Germany 2026. Every parameter lives in `params.m`, so a real car can be dropped in without changing any other code.

### Headline results
- The simulated car would place **31st of 55 in acceleration (3.85 s)** and **5th of 44 in skidpad (4.85 s)** at FSG 2026: inside the real field, for reasons that can be traced (Stage 5).
- On an endurance-style lap, **tyre grip, the differential and mass** are worth the most lap time. **10 kg is worth 0.26 s a lap**, about 8 s over a 22 km endurance (Stage 6).
- **The best roll stiffness split depends on the differential.** With an open diff, more front roll stiffness is *faster*, because it keeps load on the inside rear so the car can put power down on exit. With an ideal torque split, the same change is *slower* (Stage 6).

## Why build it on the two-track model?
A point-mass lap sim treats the car as one tyre with a fixed friction coefficient. That can't show *why* a setup change is worth lap time. Building on the two-track model means the lap sim inherits lateral load transfer and tyre load sensitivity, so changes like the roll stiffness split or CoG height show up in lap time through the right mechanism.

## Status
| Stage | Description | Status |
|---|---|---|
| 1 | Electric powertrain (`driveForce.m`) and combined-slip feasibility per tyre (`carState.m`) | Done |
| 2 | GGV envelope (`ggv.m`), checked against the two-track model's steady-state limit | Done |
| 3 | Track models as curvature against distance: skidpad, 75 m acceleration, endurance-style layout (`makeTrack.m`, `trackFromSegments.m`) | Done |
| 4 | Quasi-steady-state solver: forward/backward pass through the GGV (`lapSim.m`) | Done |
| 5 | Plausibility check against the Formula Student Germany 2026 acceleration and skidpad results (`compare_fsg.m`) | Done |
| 6 | Sensitivity study: lap time per kg, C_L·A, C_D·A, CoG height, roll stiffness split, brake balance, grip, diff (`sensitivity.m`) | Done |
| 7 | F1 parameter set, compared with a real F1 speed trace from FastF1 (the one route to validating against measured data) | Next |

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

### Stage 3: Tracks
- **Question:** How should a track be described so the solver can use it?
- **What we did:** Every track is a list of straights and constant-radius arcs, split into ~0.5 m elements, each with a **curvature** k = 1/R (positive = left). Curvature is all the solver needs: the cornering speed limit is v²·|k| ≤ a_y,max(v). x and y are only for drawing the map.
  - **Skidpad:** one steady lap of a 9.125 m radius circle (15.25 m inner diameter plus half the 3 m track width). The real event is a figure of eight, but the timed part is one full lap of each circle and the car is symmetric.
  - **Acceleration:** 75 m from a standing start.
  - **Endurance-style lap (734 m):** an *invented* layout built to the Formula SAE endurance course guidelines: straights ≤ 77 m between hairpins, constant turns 30–54 m diameter, a slalom, a chicane, two hairpins and a decreasing-radius turn. Real competition layouts change every year and aren't published as data, so this lap is for **comparing setups, not predicting a real lap time**.
- **Closing the loop exactly:** the arcs fix every heading, so a straight's length moves the end point along a fixed direction. The end point is therefore *linear* in the straight lengths, and choosing two non-parallel straights as unknowns gives two linear equations, solved with one backslash. The loop closes to 10⁻¹² m.

![Endurance-style layout](track_endurance.png)

### Stage 4: Lap time solver
- **Question:** Given the GGV and a track, what is the fastest the car can go at every point?
- **What we did:** The standard quasi-steady-state method, in three passes:
  1. **Cornering limit:** at each point, the speed where v²·|k| = a_y,max(v). Because downforce grows a_y,max with speed, gentle curves can have no limit at all.
  2. **Forward pass:** accelerate as hard as the GGV allows *given the lateral g already in use*: v²(i+1) = v²(i) + 2·a_x,acc(v, a_y)·Δs, never above the cornering limit.
  3. **Backward pass:** run the track in reverse using the braking limit, so the car always arrives at each corner able to slow down for it.
  The car's speed is the lower of the two passes. On a loop, both passes start at the slowest apex, where the speed is known exactly, which makes the lap periodic.
- **Checks (`test_lapsim`):** with a toy car (constant 1.0 g acceleration, 1.5 g braking, 1.4 g cornering) the solver matches hand calculations for the standing-start time (√(2s/a)), the steady skidpad time (2πR/√(a_y R)), the corner entry speed and the peak speed on a straight between two hairpins. An **element length study** (like a mesh study) gives 38.5356 s at Δs = 2 m and 38.5317 s at both 0.5 m and 0.25 m, so 0.5 m is converged.
- **Finding:** on the endurance-style lap (38.53 s, average 68.6 km/h, top 114.5 km/h) the car spends **51 % of the lap cornering at the limit, 31 % accelerating and 18 % braking**, and never reaches the 141 km/h top speed. Grip matters more than power on a Formula Student track.

![Speed trace](speed_trace.png)
![Speed map](track_speed_map.png)

### Stage 5: Plausibility against FSG 2026
- **Question:** Does the simulated car land inside the real field?
- **What we did:** Compared the simulated times with every scored team at [Formula Student Germany 2026](https://www.formulastudent.de/fsg/results) (official results, best time per team including penalties).

| Event | Lap sim | Would place | FSG 2026 fastest / median |
|---|---|---|---|
| Acceleration | 3.851 s | 31st of 55 | 3.369 s / 3.776 s |
| Skidpad (GGV) | 4.846 s | 5th of 44 | 4.678 s / 5.259 s |
| Skidpad (two-track model) | 4.986 s | 12th of 44 | |

- **Finding: the car is mid-field in acceleration and near the front in skidpad, and both have clear causes.** Acceleration is capped by **single-motor rear-wheel drive**: the rear tyres can only transmit about 1.1 g at launch, whereas most front-running teams run lighter four-wheel-drive cars. Skidpad is near the top because the **placeholder grip (μ = 1.6) and downforce (C_L·A = 3.0) are optimistic**, and the sim has a perfect driver. The two-track model, which solves the real slip angles with Ackermann, gives 0.14 s slower, as the Stage 2 check predicted.
- This is a **plausibility check, not validation**: it shows the model produces believable times for believable reasons, not that it predicts any particular car.

![FSG comparison](fsg_comparison.png)

### Stage 6: Sensitivity study
- **Question:** Which design changes are worth the most lap time, and why?
- **What we did:** Changed one parameter at a time from the baseline, rebuilt the GGV and re-ran all three events.

| Change | Accel | Skidpad | Endurance-style lap | Per unit (lap) |
|---|---|---|---|---|
| Tyre grip μ +0.05 | −0.053 s | −0.065 s | −0.487 s | −0.097 s per 0.01 |
| Open diff → ideal torque split | 0.000 s | −0.024 s | −0.333 s | |
| Mass −10 kg | −0.028 s | −0.026 s | −0.263 s | 0.026 s per kg |
| Downforce C_L·A +0.3 m² | −0.006 s | −0.018 s | −0.251 s | −0.084 s per 0.1 m² |
| Front roll stiffness +5 %pt (open diff) | 0.000 s | −0.004 s | −0.193 s | −0.039 s per %pt |
| Brake balance 65 → 75 % front | 0.000 s | 0.000 s | −0.126 s | −0.013 s per %pt |
| CoG height −10 mm | **+0.012 s** | −0.014 s | −0.122 s | 0.012 s per mm |
| Drag C_D·A +0.12 m² | +0.012 s | +0.004 s | +0.090 s | +0.075 s per 0.1 m² |

Over a 22 km endurance (30 laps of this layout), 10 kg is worth about **8 s** and the ideal diff about **10 s**.

- **Finding: grip, the diff and mass come first.** Downforce comes next. Adding C_L·A +0.3 m² with C_D·A +0.12 m² (a lift-to-drag ratio of 2.5) still nets −0.16 s a lap, because the lap is cornering-limited and never near top speed.
- **Finding: lowering the CoG makes acceleration *slower*.** The launch is traction-limited at the rear, and a lower CoG means less load transfers onto the rear tyres. Everywhere else, a lower CoG helps.
- **Finding: the best roll stiffness split depends on the diff.** With the open diff, +5 %pt of front roll stiffness is worth −0.193 s. With an ideal torque split, the *same* change costs +0.122 s. More front roll stiffness keeps load on the inside rear, and with an open diff that inside rear sets the drive force on corner exit. Once the diff can send torque to the loaded wheel, that benefit disappears and only the cost is left.
- **Limit of this method:** the GGV assumes every tyre peaks at once, so it can't see handling balance (understeer and oversteer). The two-track model puts the best roll stiffness split at 40 % front, below this car's 53 %, because of balance. **The two models answer different halves of the question:** the lap sim sees traction and load transfer, the two-track model sees balance. A real setup decision needs both, or a transient lap sim.

![Sensitivity](sensitivity.png)

## Usage
```matlab
test_carState     % checks on force balance, brake split, grip limits, open vs ideal diff
test_powertrain   % motor vs traction vs resistance against speed, top speed
test_ggv          % builds the GGV, plots it, compares with the two-track model
test_track        % builds the three tracks, checks they close, plots the layout
test_lapsim       % hand-calculation checks, runs all three events, element length study, plots
compare_fsg       % plausibility check against FSG 2026 acceleration and skidpad results
sensitivity       % one-at-a-time sensitivity study (rebuilds the GGV 9 times)
```
To simulate your own car or track:
```matlab
p   = params();                 % edit params.m for a different car
G   = buildGGV(p);              % build the envelope once per car
trk = makeTrack('endurance');   % or 'skidpad', 'accel', or trackFromSegments(...)
R   = lapSim(p, G, trk);        % R.t = lap time, R.v = speed trace
```
`test_ggv` and `compare_fsg` look for the TwoTrackModel repo in a folder next to this one (`../TwoTrackModel`). If it isn't there, that comparison is skipped. Everything runs in plain MATLAB, and also in GNU Octave.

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
- **Lap sim:** perfect driver, no transient yaw or roll (a slalom switches direction instantly), no tyre temperature or wear, no energy limit over a stint.
- Load transfer, aero and tyre load sensitivity as in the TwoTrackModel repo. SI units throughout.

## Next
- **Stage 7:** an F1 parameter set, compared with a real F1 speed trace from [FastF1](https://github.com/SidLade321/F1StrategyAnalysis). The parameters would be estimates, but the shape of the trace (braking points, minimum corner speeds, where the car hits its power limit) is measured data, so this is the one route to real validation.
- A limited-slip differential model between "open" and "ideal", since Stage 6 shows the diff changes which setup is best.
- Fit the tyre model to measured tyre data when available (`muxRatio` is still a friction circle).
- Energy use per lap, since electric FS endurance is energy-limited.
