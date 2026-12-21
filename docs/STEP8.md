# Spider Robot • Step 8

> Run commands from [`step13/`](../step13/). This guide describes an earlier stage of the build. Follow the [current setup](../README.md) for the assembled robot.

## One foot swing with ground contact at both ends

Use this offline planner to turn a desired foot displacement, clearance and duration into time samples of hip, knee and ankle angles, velocities and accelerations. It calculates all six legs so five planted feet can stay fixed in the world when the chassis moves.

No hardware connection, sensor, PWM or third-party package is needed. Use Python 3.6 or newer.

## First run

```sh
python3 step8.py --test
python3 step8.py --estimates
python3 step8.py --leg RM --outward 30 --lift 20 --duration 1 --estimates --csv swing.csv
```

The last two commands use the same illustrative trajectory. The right middle foot swings 30 mm outward and rises 20 mm in 1 s. The hip angle stays zero, so the example only needs knee and ankle motion. The virtual body is fixed and the other five feet stay planted. The existing local lateral offset remains in the equations. The files in examples contain this exact simulation.

At the apex the outward displacement is 15 mm. The foot travels outward at 56.25 mm/s. It is moving vertically at 0 mm/s and accelerating downward at 480 mm/s². The knee is near +15.105° and the ankle near −6.995°. The default sample grid gives about 59.93°/s peak knee speed and 73.77°/s peak ankle speed. These are predicted requirements. This example establishes no physical operating limits.

### A useful failed trial

```sh
python3 step8.py --leg RM --outward 30 --lift 60 --duration 1 --estimates
```

The provisional inward ankle bound is −30°. At 50% of swing the ankle is near −29.88°. Around 45% it reaches −30.80°. This test exposes a failure missed by checking only the start, apex and finish. Change the path to resolve a position violation. Increasing duration leaves joint angles unchanged.

### Other experiments

```sh
python3 step8.py --leg RF --move 40 0 --lift 25 --duration 1.2 --estimates
python3 step8.py --leg RM --move 40 0 --body 12 0 2 --lift 20 --estimates
python3 step8.py --speed none 40 60 --accel none 240 240 --estimates
```

The first two examples use the world axes. +X points forward, +Y left and +Z up. The second example synchronizes a 12 mm forward body translation and a 2° body yaw with the foot swing. The last example uses deliberately synthetic limits to show time scaling. Use measured joint-output limits in an actual model. Use "none" for an unknown joint speed or acceleration.

## Input conventions

| Input | Meaning |
| --- | --- |
| --leg | LF, RF, LM, RM, LR or RR. The default is RM. |
| --outward D | Signed displacement in mm along the chosen leg's initial rotating hip +x direction. The default is 30 mm. |
| --move DX DY | Alternative world displacement, in mm. It specifies the same foot's lift-off to touchdown displacement. |
| --lift H | Height over the level floor, in mm. The default is 20. |
| --duration T | Desired swing duration in seconds. The default is 1. |
| --body DX DY YAW_DEG | Total horizontal body translation in world axes and yaw during this swing. Defaults to a fixed chassis. |
| --samples N | Number of uniformly spaced samples including both ends. Default 401. The exact apex is added if missing. |
| --speed H K A | Shared positive speed magnitudes, deg/s, or none. |
| --accel H K A | Shared positive acceleration magnitudes, deg/s², or none. |
| --estimates | The provisional shared knee and ankle bounds from Step 6. The mount-specific hip caps also apply. |
| --limits FILE | Measured Step 6 position bounds from CSV instead of estimates. |
| --min-x MM | Minimum allowed outward coordinate x_EE. |
| --ankle-margin DEG | Minimum separation from either straight or folded ankle singularity. |
| --min-sigma MM_PER_RAD | Lower bound on the smallest singular value of the foot position Jacobian. |
| --min-margin MM | Additional lower bound on support margin. A larger minimum in the model takes priority. |
| --com-xy X Y | Fixed estimated body-frame COM projection in mm. Default 0,0 in the geometric demonstration. |
| --model FILE | A completed Step 7.5 mass and geometry model. Excludes --com-xy. |
| --csv FILE | Create a diagnostic CSV at a new path if the enabled sampled checks find no violation. |

The Python API accepts joint angles in radians, lengths in mm and times in seconds. The CLI and CSV use degrees for joint quantities. Mathematical signs follow the whiteboard. The ground frame W coincides with B at lift-off, so ground height is the initial foot Z. The six starting feet must be coplanar at ground level. The stationary-body example uses L for the fixed mount and H for the yawed hip frame. At h=0 their axes coincide.

## How the planner works

Let u = t/T. The phase u runs from 0 to 1. A prime below is a derivative with respect to u. The cubic comparison s3 = 3u² − 2u³ has zero endpoint speeds, but its endpoint accelerations are nonzero. The swing uses the quintic s and the independent vertical profile b. With w = u(1−u),

```text
s   = 10u³ − 15u⁴ + 6u⁵
s'  = 30w²
s'' = 60w(1−2u)
b   = 64w³
b'  = 192w²(1−2u)
b'' = 384w(1−5w)
```

The factor 64 gives b(1/2)=1. Each end of b has a triple zero. The horizontal and vertical profiles both have zero first and second derivatives at both ends, so they join a stationary contact with continuous position, velocity and acceleration. Jerk can change discontinuously. At the apex only the vertical velocity must vanish.

For world displacement d and upward unit vector e_z,

```text
p = p0 + d s + H b e_z
v = (d s' + H b' e_z) / T
a = (d s'' + H b'' e_z) / T²
```

All other feet remain fixed in W. Convert the world sample into body axes using yaw ψ, body position r and R = Rz(ψ). Here ω = (0,0,ψdot). The body also follows the quintic if a displacement is requested.

```text
p_B = Rᵀ(p_W − r)
v_B = Rᵀ(v_W − rdot) − ω × p_B
a_B = Rᵀ(a_W − rddot) − 2ω × v_B − ωdot × p_B − ω × (ω × p_B)
```

Subtract the fixed hip mounting position from p_B and rotate all three quantities by Rz(−alpha_i). These are now in L. A planted foot has zero world velocity and can have nonzero body-relative velocity. This matters when joining swing to stance.

Solve the home-connected inverse kinematics. The code unwraps h and k to maintain continuity across the atan2 cut. It checks the forward position, singularities and any entered joint travel limits before accepting a sampled plan. Velocities and accelerations use the analytic Jacobian from Step 7. With χ = k + a,

```text
J qdot  = v_L
J qddot = a_L − Jdot qdot

xdot = −L1 sin(k) kdot + L2 cos(χ) χdot
Jdot qdot = Rz(h) [
   −L1 cos(k) kdot² − L2 sin(χ) χdot² − x_EE hdot²,
    2 hdot xdot − dy hdot²,
   −L1 sin(k) kdot² + L2 cos(χ) χdot²
]
```

Both solves use the existing structured inverse. The bias term is calculated directly from the link geometry. No numerical differentiation of servo commands is needed.

### Choosing the duration

First calculate all poses and their phase derivatives as a unit-duration plan. For each leg, joint and phase sample, compute the duration each entered cap requires. Choose the largest of the requested duration, abs(q')/speed_limit and sqrt(abs(q'')/accel_limit). Apply that single clock to every foot and the chassis. Displacements stay fixed. Velocities scale as 1/T and accelerations as 1/T². If the limits are unknown the requested duration remains an example. A sampled duration bound is not a proof of the continuous extrema or a dynamics-based time optimum.

## Connect the Step 7.5 and Step 6 inputs

```sh
python3 stance.py --template robot.json
python3 workspace.py --make-limits limits.csv
```

Enter the measured masses, centers, geometry and initial angles in robot.json. See STEP75.md for the CAD reference frames. The JSON hip, upper and lower masses describe one copy of an assembly. Position limits in the CSV may be shared or specific to a leg. See STEP6.md for CSV details. Then use the completed files.

```sh
python3 step8.py --model robot.json --limits limits.csv --outward 30 --lift 20 --csv trial.csv
```

A completed model recalculates the moving centers of all assemblies, gravity compensation and approximate holding torques throughout the swing. The statics solver uses nonnegative vertical loads and balances forces and moments on a horizontal surface. It tries to satisfy configured holding torque bounds. The reference mode keeps a fixed COM projection, computes normalized load shares and leaves absolute forces and torques unknown.

The other five feet provide support for the full swing. This includes the unloaded instant at either end. The planner evaluates separate six-contact static states before lift-off and after touchdown. It does not schedule load transfer in time. Static support loads do not model inertia, traction during acceleration, impact, roll, pitch, uneven terrain or collisions. These checks are an initial screen for slow motion.

The report shows the earliest sampled violation for each distinct reason, the swing leg's ranges, peak rates and accelerations, and the lowest singular value and support margin. Unknown values are identified separately. Increase the grid density near a boundary. Discrete checks can miss extrema or obstacles between samples.

## Output and code

The CSV contains six rows per phase, grouped by time. Each row identifies the leg and its contact role. Columns give world and mount position, velocity and acceleration, joint angles and their first two time derivatives, x_EE, the smallest singular value, projected COM, signed support margin, load fraction, ground force and static torques. Unknown absolute loads and torques are blank. Existing paths are never overwritten. Exit 0 means no enabled sampled check found a violation. Exit 1 reports a flagged path. Exit 2 reports invalid input, failed inverse kinematics, a singular solve or an output error.

These are offline position targets and diagnostics. No actuator calibration, live controller, or permission to drive the robot is implied. Desired rates are for planning. The later position controller will need calibrated angle-to-pulse mappings and measured tracking limits.

To use the planner from Python, import it from the program directory.

```python
from trajectory import plan
from workspace import estimates

trial = plan(leg='RM', outward=30, height=20, duration=1, limits=estimates())
print(trial.issues, trial.unknown)
for frame in trial.frames:
    rm = frame.legs['RM']
    q, qdot, qddot = rm.joints
    print(frame.t, q, qdot, qddot, frame.statics['margin_mm'])
```

- trajectory.py contains the equations, ground-frame transformations and time scaling.
- step8.py handles terminal output and CSV creation.
- test_trajectory.py verifies derivatives independently using neighboring positions, moving frames, singular cases, torque and margin failures, planted contacts and duration scaling.
- STEP6.md, STEP7.md and STEP75.md document earlier calculations. Run the earlier modes as subcommands workspace, jacobian and statics with `python3 .`.

## Reading

Lynch and Park, Modern Robotics, Chapter 9. See [§§9.1–9.2 on paths and time scaling](https://modernrobotics.northwestern.edu/nu-gm-book-resource/9-1-and-9-2-point-to-point-trajectories-part-1-of-2/), [cubic and quintic polynomials](https://modernrobotics.northwestern.edu/nu-gm-book-resource/9-1-and-9-2-point-to-point-trajectories-part-2-of-2/), [§9.3 on via points](https://modernrobotics.northwestern.edu/nu-gm-book-resource/9-3-polynomial-via-point-trajectories/) and [§9.4 on dynamic time scaling](https://modernrobotics.northwestern.edu/nu-gm-book-resource/9-4-time-optimal-time-scaling-part-1-of-3/). The sixth-degree clearance function is a design choice for this leg.
