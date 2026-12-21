# Spider Robot • Step 15

> Run commands from [`step13/`](../step13/). See the [current setup](../README.md) for walking and shutdown.

## Start here

The Step 14 relay and Step 15 clearance code is included in this repository. Stop any running robot programs, support the chassis and keep servo power off before changing the software. Preserve the Jetson’s local calibration files.

```sh
python3 test_clearance15.py
python3 clearance15.py --all
```

To run only one offline case, use `python3 clearance15.py --gait wave --move arc-left`. The default case is ripple forward. Run `python3 step12.py --test-all` for the earlier offline math tests.

After the offline checks pass, keep servo power off and the plate level. The Bluetooth preview uses the saved controller map and IMU level.

```sh
python3 wireless13.py --walk --bus 1
```

Follow the prompts. Check the projected gap, state transitions, replay and timing report. Review any rejected motion or frame taking 20 ms or longer. This command runs the planned motion with live input and has no PWM output. The offline tests do not open any devices.

## Limits from the drawing

| Legs | Hip h from the mount axis | Knee k in preview | Ankle a in preview |
|---|---:|---:|---:|
| LF, RF, LR, RR | −40° to +40° | −35° to +70° | −30° to +100° |
| LM, RM | −30° to +30° | −35° to +70° | −30° to +100° |

The knee and ankle intervals are provisional. The inverse-kinematics branch and singularity limits can narrow these intervals. A tighter calibrated range wins. A wider range cannot enlarge the hip limits. Zero is the drawing pose of each mount. Determine each center and direction separately. No common pulse width is assumed.

## How a proposed command is checked

1. Reconstruct H, K, A and EE for all six legs in the same body frame. Top view uses x forward and y left. The radii follow the yawed mount plane, with no allowance for crossing at different heights.
2. At hip heading α + h, the radial distances of K, A and EE are L0, L0 + L1 cos(k) and L0 + L1 cos(k) + L2 sin(k + a). Each projected line segment has round ends. Use a 35 mm radius throughout. To include the signed foot offset, the lower link also gets |dy| = 2.472 mm of padding with the current model.
3. Form the independent ranges of h, k and a between consecutive commands. Include both nominal angles and the angles reconstructed from the actual rounded ticks if a calibrated map is in use. Expand each range by the supplied error bound. The first command is checked at drawing zero. A powered startup from an unknown pose lies outside this calculation.
4. Use the center of each angular range. Write u_h, u_k, u_a for its half-widths in radians. A conservative displacement allowance for each link follows from arc length and the triangle inequality.

```text
b_K  = L0 u_h
b_A  = b_K + L1 (u_h + u_k)
b_EE = b_A + hypot(L2, dy) u_h + L2 (u_k + u_a)
```

5. For each of the 15 pairs of legs, consider all 9 pairs of links. The lower bound on the gap is the distance between the two finite segments at the midpoint, less both padded radii and both displacement allowances. Bounding boxes skip pairs that cannot set the minimum. The entire interval must clear a further 5 mm. For two plain 35 mm radii at rest, the centerlines must be more than 75 mm apart.
6. If the test cannot certify the interval, it rejects the complete frame before PWM output. The walking controller enters STOP. It never clips one hip to keep walking. Rejection can also mean the uncertainty or command step is too large. A negative bound by itself does not demonstrate actual contact.

The range test allows different servos to reach their targets at different times. It covers motion within the checked joint ranges. It cannot cover excursions beyond them. For the displacement-bound method, see [Steven LaValle, Planning Algorithms §5.3.4](https://lavalle.pl/planning/node217.html).

## Interpreting the results

The default model uses the working hip layout in millimeters. Front and rear pivots are at x = ±90 and y = ±72. Middle pivots are at x = 0 and y = ±96. Left headings are 45°, 90° and 135°, mirrored on the right. Adjacent same-side hip pivots are 93.145 mm apart. The drawing-zero projected gap is 23.145 mm.

The included 24-case test uses the standard 50 Hz controller, a simulated level IMU, 12 mm lift and 6 s cycles. It runs forward, reverse, left, right, both turns and two combined steering commands in ripple, wave and tripod. Each case has 551 complete frames. All six legs must swing and land, and releasing L1 must stop the controller. The lowest gap bound in the default tests was 22.603 mm on a left arc in wave gait at 6.96 s, RF H–K against RM H–K. The gap includes the motion allowance. The spare margin above the requested gap was 17.603 mm. These results use ideal angle tracking.

The offline rejection test also checks a deliberately bad transition. Both endpoints pass with 5.695 mm and 5.902 mm of modeled separation. At the midpoint the LF and LM lower-link envelopes overlap by 5.785 mm. The test sends no commands to hardware.

![The leg envelopes clear at the endpoints and overlap halfway through the test](clearance15.png)

## Before any powered gait

- The measured 70 mm width is approximate. Confirm the actual pivots, link dimensions and maximum projections of brackets, servo cases, feet, fasteners and cables through travel. The current model checks leg against leg only. Body contact, ground contact, cable snags, support, current capacity and motor tracking each need separate checks.
- The physical relay pin assignments stay unchanged. BOARD 24 feeds 0x40 and BOARD 11 feeds 0x41, both active high. Do not infer that two rails are isolated just from a relay click. Follow the existing Step 14 electrical checks.
- Step 14 single-joint center and sequence tools work in ticks. They lack the full set of actual angles, so they cannot check all leg clearances. Support the limbs individually and keep surrounding legs clear. Start with center calibration. Never run the collision-test poses on the robot.
- Full-body Step 12 PWM requires the 18 measured and matching Step 14 centers and prescales, a complete calibrated actuator map, and a verified assembly profile. The other existing hardware and controller checks still apply. No such verification is supplied in this release.
- The example profile is inactive. `radii_mm` lists H–K, K–A and A–EE, each at least 35. `min_gap_mm` is the extra surface gap, at least 5. `tracking_error_deg` requires positive worst-case angular error bounds for h, k and a across all legs, including calibration uncertainty, lag, play, overshoot and load. Tick rounding is checked separately. Blank fields are deliberate. An absent profile uses nominal tracking for previews. A malformed active profile rejects the run.
- Before using a measured profile, reconcile any differences with the geometry in `spider_math_hip.py`. The dimensions in the profile are checked against the model. They do not override it. Use `clearance15.json` next to the scripts only with measured values. Keep `verified_on_assembly` false until the geometry and bounds have been established. Rerun all offline checks after any change. Without those measurements, stay in preview.
