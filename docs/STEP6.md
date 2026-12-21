# Spider Robot • 06

> Run commands from [`step13/`](../step13/). This guide describes an earlier stage of the build. Follow the [current setup](../README.md) for the assembled robot.

## Workspace and joint limits

The calculator evaluates kinematics offline. It reads no sensors and sends no servo commands.
Use Python 3.6 or later. The Python standard library is sufficient. All angles in Python are in
radians. CSV angles and terminal output use degrees. Lengths are millimeters.

## Run the workspace calculator

```sh
python3 workspace.py
python3 workspace.py --estimates
python3 workspace.py --estimates --shift 20 0 0
python3 workspace.py --estimates --height 160
python3 workspace.py --estimates --target RM 10 -216 -145
python3 workspace.py --test
```

The first command gives the link-only boundaries from home. The second applies your provisional
shared ranges as an example. The hip limits depend on the mount. The next three check single poses only. A passing endpoint alone does not verify the path to it.
Use --dy 0 if the assembled foot has no net lateral offset.
The frame and kinematics modules are in the same directory as the calculator.

## Parameters and zero references

The bounds are input variables. To use symbols in your own Python project, pass radian values
to shared_limits(h_min, h_max, k_min, k_max, a_min, a_max) in workspace.py. Leave a pair
as None, None when it is unknown. The example applies only the rounded choices from your notes.
It treats the servo default as the whiteboard zero. If they differ, convert endpoints first.
No extra margins are assumed. The knee is provisionally -35 to +70 degrees and the ankle
-30 to +100 degrees. The ankle reference at a=0 is perpendicular to the upper link.
At a=90 degrees the links straighten. The home branch stops there even when the actuator
can physically rotate farther. The other branch is not followed.

## What the values mean

- The origin is the center of the hip plane. X points forward, Y left and Z up.
- Home has h = k = a = 0. A positive hip angle turns counterclockwise from above. Positive k raises
  the ankle near home. Positive a swings the lower link outward from the downward perpendicular to KA.
- The calculator uses the outward, home-connected inverse solution with x_EE positive and cos(a)
  positive. The full limb could have other configurations. No branch switching occurs.
- The side-view distance D is the distance from the projected knee to the foot. The H-to-EE lateral
  offset is carried by hip rotation. The distance D does not include a lateral component.
- H is height from level ground to the hip plane. Body ground clearance needs a separate underside
  measurement. --height keeps all horizontal home coordinates fixed.
- --shift moves the feet relative to the fixed body. For a pure translation of the body with the
  feet planted, reverse the sign of the body displacement.
- --target takes a single absolute foot position in body coordinates. This checks only that leg.

## Enter measured limits

```sh
python3 workspace.py --estimates --make-limits limits.csv
python3 workspace.py --limits limits.csv
python3 workspace.py --limits limits.csv --shift 20 0 0
python3 workspace.py --limits limits.csv --require-all
```

The first command writes one row per hip plus common knee and ankle estimates.
Omit `--estimates` to start with blank numeric fields. The older `shared_limits.csv` shows
how to share an interval using the ALL row label. A leg-specific row overrides a shared
range. The solver caps hip travel at ±40° for the front and rear legs and ±30° for the middle legs.
An individual row with all three numeric cells blank cancels the shared range for that joint.
Use --limits to read the file you specify. --estimates always uses the built-in example. Enter signed min_deg and max_deg in the drawing convention, each between
-180 and 180. The optional margin_deg is a nonnegative inward margin on each end. A blank margin
means zero. For a joint with no measurements, leave all three numeric cells blank. A single
recorded center pulse cannot establish travel, slope or joint zero.

Use the common range allowed by actuator travel and assembled mechanism geometry, expressed in the
same joint coordinates. If a range depends on the other joints, a fixed interval is insufficient
to describe all configurations. Use bounds known across the intended poses or add a coupled
clearance check before planning. Do not infer limits by driving a servo against a stop.

A positive angular clearance means the joint is inside both guarded bounds. Negative means it
exceeds a bound. The terminal shows the smallest known clearance for each evaluated leg.
Unknown joints never count as measured. --require-all rejects incomplete data.
Exit 0 indicates the requested calculation completed without a known failure. Missing constraints
can still exist. Exit 1 flags a blocked pose. Exit 2 indicates invalid input or a failed solve.
A summary can still identify a geometric boundary when no physical travel limits are known.

## How the path boundaries are calculated

For each leg the code first removes its fixed mounting transform. With x = x_EE, z = Z_L,

    x² = X_L² + Y_L² - dy²
    D² = (x - L0)² + (z + dz)² = L1² + L2² + 2 L1 L2 sin(a)

For the reference pose at H0 = dz + L2, x0 = L0 + L1. The straight-leg boundary at this height is

    x_max = L0 + sqrt((L1 + L2)² - L2²).

For a shared fore/aft foot shift s, define B = x0 cos(alpha) - dy sin(alpha) and
C = x0 sin(alpha) + dy cos(alpha). Rotating a vector preserves its length, so

    x(s)² = (B + s)² + C² - dy² = x0² + 2 B s + s².

For this layout C² > L0² + dy² for every leg. Consequently x(s) > L0, D >= L2, and there is no
inner reach gap on this path. Its two outer endpoints are -B ± sqrt(B² + x_max² - x0²).
The closest endpoint on each side across all six legs bounds the common motion.

With measured bounds, the solver splits each fore/aft path at possible reversals. x turns at -B,
and the ankle varies monotonically with x on this slice. At constant height k can also reverse
where k + a = 0, which is x = x0, at s = 0 or -2B. Hip yaw is monotone because |C| > |dy|.
Within each segment bisection locates the first angle violation to numerical precision. This
avoids jumping over a violation that disappears by the end of the path. If the chassis changes
substantially, verify these geometry assumptions before reusing the path calculation.

For positive body rise with the home feet planted, x = x0, the hip angle stays fixed, the ankle
angle increases and the knee angle decreases. The straight-leg boundary is

    H_max = dz + sqrt((L1 + L2)² - L1²).

The drop path runs from H0 down to the first bound or H=dz, keeping the foot at or below
knee level. On both vertical paths, a decreases and k increases as H decreases.
For a fixed x0 and H >= dz, two useful candidate boundaries are

    H(a) = dz + sqrt(L2² + 2 L1 L2 sin(a))
    H(k) = dz - L1 sin(k) + sqrt(L2² - L1² (1 - cos(k))²).

The positive square root in H(k) corresponds to the foot below the ankle. Use a candidate
only if it is real, on the chosen branch, on the path from home and within all other bounds.
For the provisional estimates, a_min stops lowering and k_min stops raising.

The local outward path increases x_EE while holding h=0 at height H0 for each leg. This differs
from moving every foot by the same displacement in body X. The summary also gives the shared
hip interval needed for the fore/aft sweep, which is a requirement rather than a measurement.

The reported limits are upper bounds given the checks in use. The calculator flags singular
poses. It does not choose a physical near-singularity margin. Collisions, cable clearance,
grip, balance, speed, torque, tracking error and load capacity require other checks.
The shared foot shift is a kinematic excursion, not a gait stride.

## Reading

Lynch and Park, *Modern Robotics*, section 2.5 and Figure 2.12(a) for workspace,
Chapter 6 Figure 6.1 for two-link geometry, section 5.3 for singularities and
section 10.2.1 for collisions in configuration space.

[Authors' preprint](https://hades.mech.northwestern.edu/images/7/7f/MR.pdf)
