# Spider Robot · Step 9

> Run commands from [`step13/`](../step13/). This guide describes an earlier stage of the build. Follow the [current setup](../README.md) for the assembled robot.

## Six-leg gait generation

Plan a walking cycle offline, inspect all 18 joint trajectories and compare the support conditions for wave, paired ripple and alternating tripod. The code is standard-library Python 3.6+. It sends no PWM or other hardware commands. The three default simulations use a fixed center of mass at the body origin, the existing geometry, a flat floor and point contacts. The numerical choices below are examples.

## Run

Compare the gaits or write the simulation results to a CSV file.

```sh
python3 step9.py --test
python3 step9.py --gait all --estimates
python3 step9.py --gait ripple --stride 30 0 --period 6 --lift 20 --duty 0.70 --estimates --from-rest --csv walk.csv
```

The three commands above run the offline tests, compare one steady cycle of each gait, and generate a complete start, cruise and stop. Each leg has one swing per cycle. Each group starts together. All cycles share the same duration.

**Files to inspect first**

* `examples/compare.txt` compares the three periodic gaits using the same body stride, period and lift.
* `examples/ripple_from_rest.txt` and `examples/ripple_from_rest.csv` contain the complete 18 s example. Look at the RF and LM rows at the same time, then the LF and RR rows. During stance a foot's world position stays constant while its mount coordinates change.
* `gait.py` implements timing, stance anchors, torso motion, load transfer and the period calculation. `step9.py` provides the interface and export. `test_gait.py` independently checks support distances, contact timing, velocities, accelerations and constraints.
* Previous calculators remain available through `python3 .` with the subcommands `swing`, `statics`, `jacobian` and `workspace`. Read STEP8.md, STEP75.md, STEP7.md and STEP6.md for their parameters. For instance, `python3 step8.py --estimates` reproduces the previous single-foot example.

## 1 · One clock for six legs

Let P be the full cycle period, r = (t − t₀)/P the unwrapped cycle count and β the fraction each leg spends in stance. The local leg phase φᵢ = (r − δᵢ) mod 1 wraps to [0,1). A leg lifts at its offset δᵢ. Define w = 1 − β. A leg swings when 0 ≤ φᵢ < w. It otherwise supports the body. In swing, the Step 8 input is uᵢ = φᵢ/w. The T in that step is now wP.

| Gait | Order of swing groups | G | Minimum β | Default β |
| --- | --- | ---: | ---: | ---: |
| Wave | RF → LF → RM → LR → RR → LM | 6 | 5/6 | 0.85 |
| Paired ripple | (RF, LM) → (LF, RR) → (RM, LR) | 3 | 2/3 | 0.70 |
| Tripod | (RF, LM, RR) → (LF, RM, LR) | 2 | 1/2 | 0.55 |

Labels start with L for left or R for right. The second letter means front, middle or rear. Wave and tripod reuse the existing project order. The ripple grouping is a design choice. For each row the group index j starts at 0. Its members have δᵢ = j/G. As a result the only difference between gaits in the clock is the membership list and β. The schedules repeat. The default reserved time between successive swing groups is 10% of each group's slot.

To avoid overlap of swinging groups we impose wP ≤ P/G. This yields β ≥ 1 − 1/G. Each interval with all six feet down lasts P(1/G − w). At equality the interval vanishes, leaving no time to redistribute load. A larger β retains contact longer but compresses the swing at the same P. The software checks both one-sided support sets even at zero handoff duration. The actual number of contacts is determined by the schedule. The average over a full moving cycle is 6β.

## 2 · Stride and anchors

Use +X forward, +Y left, +Z up in the body. At time zero the ground frame agrees with these axes. The ground height is determined by the nominal feet, which must be coplanar. Each nominal body-frame foot position cᵢ is the forward kinematics of the neutral leg angles, including the fixed mount. These angles may be supplied in the model.

Consider straight steady motion with horizontal stride vector d (mm per full cycle). Body velocity is d/P. The body moves βd during stance and (1 − β)d during swing. For a stance centered on cᵢ, the body-frame foot starts stance at cᵢ + βd/2 and ends stance at cᵢ − βd/2. The same foot moves d in the world from lift-off to touchdown. The chassis advances only d/G between swing group starts. These three distances serve different purposes.

Let ℓ = r − φᵢ be the latest lift-off in unwrapped cycles. Let Aᵢ(x) be the world position that the nominal foot would have if rigidly attached to the chassis at cycle x. Place the actual stationary contact at the middle of its stance.

```text
previous anchor  p₋ = Aᵢ(ℓ − β/2)
next anchor      p₊ = Aᵢ(ℓ + 1 − β/2)
s(u) = 10u³ − 15u⁴ + 6u⁵
b(u) = 64u³(1−u)³

swing   p_W = p₋ + (p₊ − p₋)s(u) + H b(u) e_z
stance  p_W = p₊
```

The next lift begins from exactly the previous landing. For straight steady motion the equivalent body coordinates are

```text
swing   p_B = cᵢ + [s(u) − φᵢ − β/2] d + H b(u) e_z
stance  p_B = cᵢ + [1 − β/2 − φᵢ] d
```

At either end of swing the body-relative foot velocity is −d/P. Both world derivatives are zero at the endpoints. Directly using a rest-to-rest curve in the body frame would break the velocity match to stance.

Turning uses the same anchors with Aᵢ(x) = r_B(x) + Rz(ψ(x))cᵢ. The command (DX,DY,turn) specifies a constant body-frame twist per full cruise cycle. With ψ = x·turn, body displacement is (a DX − b DY, b DX + a DY, 0), where a = sin(ψ)/turn and b = 2sin²(ψ/2)/turn. As turn goes to zero a goes to x and b to zero. With yaw, the input DX and DY are integrated body-frame velocity components. The final world displacement follows an arc. The polynomial interpolates the chord between each foot's two anchors. Step 8 transforms world coordinates and their derivatives into each mount and solves IK plus two Jacobian systems.

## 3 · Starting, stopping and turning

The default periodic plan starts in mid-walk with the correct previous contact for each leg. It is suitable for analyzing steady movement. Do not jump from a standing robot to its first sample.

`--from-rest` adds one cycle before and one after the requested cruise cycles. Let N be the total number of cycles including those two. Replace x by the progress function λ(x) when calculating the chassis pose and the anchors. The gait clock itself still ticks uniformly.

```text
F(x) = (5/2)x⁴ − 3x⁵ + x⁶       F′(x) = s(x)
λ(x) = F(x)                      for 0 ≤ x < 1
λ(x) = x − 1/2                   for 1 ≤ x ≤ N−1
λ(x) = N − 1 − F(N−x)            for N−1 < x ≤ N
```

Speed begins and ends at zero. Each ramp covers half a cruise stride. The first swing starts at the actual neutral world position and the last swing lands at the neutral world position for the final chassis pose. The two endpoints must have the same joint angles and zero joint velocity and acceleration. The first group is assumed unloaded at lift-off. Establishing that initial load distribution physically is outside this planner. At the end the last gap transfers support back to all feet. Zero stride with zero turn keeps every foot planted. Parameters are fixed for one plan. Changing commands or gaits online requires retaining the actual ground anchors and managing the next steps separately.

## 4 · Support throughout the cycle

Take the convex hull of stance foot positions in body XY. For each edge e = b−a of its counterclockwise boundary, the signed perpendicular distance of the COM projection C from that edge is cross₂(e,C−a)/|e|. The smallest value is the support margin. A zero or negative margin fails. The program checks both sides of contact changes, including the old support polygon just before a landing. For the straight constant-speed demo, every edge clearance is affine in time between contact changes. The independent endpoint calculation in the tests therefore checks the exact minimum for that model.

Static normal load fractions fᵢ must be nonnegative, sum to one and satisfy Σ fᵢ pᵢ,xy = C. Step 7.5 selects the solution closest to equal sharing, applying supplied static torque constraints. During the all-feet-down interval the planner solves the outgoing and incoming support distributions at the **same current pose**, extends both to six entries with zeros, then blends them using s(y), where y is the fraction through the gap. The blend conserves force and moment since both input distributions satisfy the same linear equilibrium equations. The resulting forces and torques are checked again with a complete component model. An infeasible subset is reported as a failure of this specific transfer rule.

These loads are model predictions. Actual contact and load transfer require sensing or suitable control. The polygon uses available stance contacts. A foot can be at ground level and carry zero force at a boundary.

## 5 · Retiming and checks

All joint derivatives are first calculated per unit r. Solve for one period using the largest constraint across every leg, joint and sample including any ramps.

```text
P_used = max(P_request, max |q′|/speed_cap, max sqrt(|q″|/accel_cap))
qdot = q′/P_used
qddot = q″/P_used²
```

Only supplied caps enter this calculation. The period changes the whole body's velocity while preserving stride, phase and foot geometry. For example, a **synthetic** ankle cap of 50 deg/s extends the default wave example from 6 to about 8.36 seconds. The sample time floor does not include inertial torque or guarantee all continuous extrema. Increase the number of intervals near a boundary and allow engineering margin.

| Input | Meaning |
| --- | --- |
| --gait wave, ripple, tripod or all | Choose one preset or compare all three. |
| --stride DX DY, --turn DEG | Integrated command per cruise cycle in body axes. Defaults to 30 mm forward with zero turn. |
| --lift MM, --period S | Maximum height above the floor and requested cycle time. Defaults to 20 mm and 6 s. |
| --duty BETA | Override the stance fraction. The default depends on the gait. |
| --cycles N, --from-rest | Number of cruise periods, optionally with two extra ramp periods. |
| --slices N | Even number of intervals per swing. Default 80. Each positive gap has at least 4 intervals. |
| --estimates or --limits CSV | Provisional shared knee and ankle travel or measured Step 6 bounds. The mount-specific hip caps also apply. |
| --speed H K A, --accel H K A | Positive magnitudes in deg/s and deg/s². Write none for unknown values. |
| --model JSON or --com-xy X Y | Complete Step 7.5 model or fixed COM in body mm. Without a model the default COM is centered, absolute loads and torques are blank. |
| --min-margin MM | Require a positive reserve beyond the support boundary. The model's minimum still applies. |
| --min-sigma MM_PER_RAD, --min-x MM, --ankle-margin DEG | Step 7 and workspace thresholds. |
| --csv FILE | New diagnostic path for one unflagged plan. No overwriting. |

Examples from the program directory

```sh
python3 step9.py --gait wave --speed none none 50 --estimates
python3 step9.py --gait tripod --turn 5 --stride 15 0 --cycles 2 --from-rest --estimates
python3 step9.py --gait wave --duty 0.88 --slices 200 --estimates
python3 step9.py --gait ripple --model robot.json --limits limits.csv --csv measured.csv
```

For the last command, first fill in the measurement files. See STEP6.md and STEP75.md. The templates are included. Body and leg mass properties must come from your measurements. The fixed mount layout and angles are editable. Before relying on the estimates confirm the servo defaults agree with the drawing zeros. Unknown parameters are listed in the terminal.

The CSV uses mm, seconds, degrees, newtons and N m. It has six rows at each instant. Sampling is denser during swing and includes exact switches. Use the actual time column. At touchdown, margin_mm uses the new set of available contacts and prior_margin_mm gives the old supporting set where it may be limiting. Swing u is blank during stance. At a repeating endpoint the first swing starts again. Use the closing sample once if concatenating cycles.

Exit status 0 means no enabled sampled check found a violation. Status 1 flags a plan. Status 2 indicates an invalid input, IK or singularity failure, or a file error. This is a geometric and quasi-static screen. It omits terrain, slip, collisions, impact, compliance, actuator tracking, body roll and pitch, and full inertial torques.

## 6 · Read and extend

* Lynch and Park, *Modern Robotics*, [§§9.1–9.2 on time scaling](https://modernrobotics.northwestern.edu/nu-gm-book-resource/9-1-and-9-2-point-to-point-trajectories-part-2-of-2/), [§5.3 on singularity checks](https://modernrobotics.northwestern.edu/nu-gm-book-resource/5-3-singularities/) and [§9.4 on dynamics-based time scaling](https://modernrobotics.northwestern.edu/nu-gm-book-resource/9-4-time-optimal-time-scaling-part-1-of-3/).
* [Smart Gait, §3.2](https://doi.org/10.1186/s10033-024-01000-0) covers the relationship between cycle period, duty and phase differences in a hexapod.
* David Wettergreen, [Robotic Walking in Natural Terrain, chapter 6, figures 6-5 through 6-8](https://publications.ri.cmu.edu/storage/publications/pub_files/pub1/wettergreen_david_1995_1/wettergreen_david_1995_1.pdf#page=94) compares wave, tetrapod and tripod coordination. The specific order, timings, centered anchors and transfer rules here are choices for this robot.
