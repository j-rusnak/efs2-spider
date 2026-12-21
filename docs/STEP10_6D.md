# Spider robot · Step 10 in six degrees of freedom

> Run commands from [`step13/`](../step13/). This guide describes an earlier stage of the build. Follow the [current setup](../README.md) for the assembled robot.

Use the same six legs, neutral angles, hip mount locations and body axes as the earlier steps. The chassis pose now has a full 3D position and a rotation matrix. Foot contacts remain points. Run these examples with Python 3.6 or later. The offline planner uses the standard library. It never writes to the servos.

## Start with the planted test

```sh
python3 step10_6d.py --posture 3 0 0 --estimates
```

The feet stay on the floor while the body rolls left side up by 3 degrees over one cycle. In the supplied geometry the left middle knee reaches about −9.03° and the right middle knee reaches +8.98°. The feet have zero world velocity. These are geometric predictions. The current model applies mount-specific hip caps. Actual actuator performance requires measurement.

## Choose a calculation

| Goal | Arguments after python3 step10_6d.py |
| --- | --- |
| Lift the body by 5 mm with all six feet down | `--posture 0 0 5` |
| Match the old forward left turn | `--twist 0 0 1 5 0 0 --estimates` |
| Hold a general body twist for a six-second simulation | `--twist 0.4 -0.3 1 4 1 0.5 --estimates --csv trial.csv` |
| Change body pose with all six feet planted | `--twist 0.4 -0.3 1 4 1 0.5 --plant --period 1` |
| Walk a curve with independent tilt and height | `--velocity 5 0 1 --posture 2 -1 4 --from-rest --estimates` |
| Translate in fixed world axes while turning | `--velocity 5 0 1 --frame world --posture 2 -1 4` |
| Simulate normalized left X, left Y and right X | `--sticks 0 -1 -1 --posture 2 -1 4` |
| Follow the earlier route with a tilt target | `--route examples/steering.csv --posture 1 -1 3 --estimates` |
| Run all offline tests | `--test` |

Run the earlier tools from `step13` using `python3 .` with a subcommand such as `gait`, `swing` or `workspace`.

### Units and ordering

* Use mm, s and radians in Python. On the command line use mm, s and degrees. Every angular quantity in the output CSV includes its unit.
* Positive X is forward, Y is left and Z is up. Positive roll raises the left side. Positive pitch lowers the front. Positive yaw turns left.
* `--twist WX WY WZ VX VY VZ` uses angular rates first. In the default body mode these are measured along the instantaneous body axes. A forward velocity in a pitched frame has a world vertical component. A held angular velocity keeps changing orientation.
* With `--twist --frame world`, angular velocity and the linear velocity of the moving body origin are given in fixed axes. This is the common operator convention. For an actual space twist use `rigid.advance(T,V,dt,'space')`.
* `--velocity VX VY YAW_RATE` takes a horizontal walking command. Body mode uses heading only. World mode uses world X and Y. `--posture ROLL PITCH RISE_MM` adds bounded target angles and vertical displacement. It eases from zero to the targets in one period, then holds them. A rest-to-rest route eases back to level during its final period. Without a horizontal or yaw command, the planner keeps all six contacts fixed.
* `--period` defaults to 6 s and `--cycles` defaults to one. A steady walking example starts in motion. `--from-rest` adds one acceleration and one braking cycle. In twist mode, braking brings velocities to zero at the new pose. The new pose can differ from the initial one. Never loop an arbitrary joint sequence. Targets that exceed reach require a different motion.
* The default ripple gait uses 70% stance and a 20 mm lift. All example values are adjustable. `--plant` holds every contact even when the chassis moves or rotates. The robot can only travel a limited distance this way.

## Equations and implementation

### 1. Represent motion

Use T = (R, r) to carry a body point into world coordinates as r + R x. ZYX display angles give R = Rz(ψ) Ry(θ) Rx(φ). The angular velocity is the vector of Rᵀ Ṙ. Euler rates transform through

```text
ωx = φ̇ − ψ̇ sin θ
ωy = θ̇ cos φ + ψ̇ sin φ cos θ
ωz = −θ̇ sin φ + ψ̇ cos φ cos θ
```

The inverse angle-rate map is singular at pitch ±90°. The rotation matrix integration has no such singularity. The walking policy needs a horizontal projection of body X to define heading.

For the angular-first body twist V = (ω,v), the linear part is v = Rᵀ ṙ. With [x] y = x × y, the upper row of blocks of [V] is ([ω],v) and its last row is zero. For constant V, T_next = T exp([V] dt). Define Q = [ω dt], a = ‖ω dt‖ and u = v dt. Then

```text
R_next = R (I + A Q + B Q²)
r_next = r + R (I + B Q + C Q²) u
A = sin(a)/a     B = (1−cos(a))/a²     C = (a−sin(a))/a³
```

The limits are 1, 1/2 and 1/6. See rigid.exp6 for the small-angle series. For a true space twist use V_s = Ad_T V_b = (Rω, r × Rω + Rv). This second term includes the change of reference point. When both measured velocities refer to the chassis origin, use rigid.world_at_origin_to_body to change axes only.

### 2. Keep feet on the ground

A nominal foot c_i comes from body_fk with the neutral angles. The world origin is initially at the center of the chassis, so the flat floor is at the original common foot Z. The reference footprint uses horizontal position and heading only. Changing height or tilt leaves its pattern fixed. At lift-off predict the next stance midpoint, t_lift + (1−β/2)P. In a known plan evaluate the reference footprint there. For changing commands, spatial.target_on_lift provides a constant-command prediction. Keep each destination fixed through swing. Hold the world point fixed in stance. The included Step 8 profiles handle swing and vertical clearance.

### 3. Transform to the leg and solve

For a world foot y and current body position r, express the foot in B as x = Rᵀ(y−r). The following are derivatives of the coordinates in B. The angular acceleration α is the derivative of the angular velocity components in B.

```text
ẋ = Rᵀ(ẏ−ṙ) − ω × x
ẍ = Rᵀ(ÿ−r̈) − α × x − 2ω × ẋ − ω × (ω × x)
```

For a planted foot this gives ẋ = [x]ω − v. Apply Rz(−α_i) to x−b_i, ẋ and ẍ, subtracting the fixed mount location only for position. Solve the previous IK for h, k and a. The 3×3 point Jacobian gives the rates and accelerations. The 3×6 matrix in rigid.stance_matrix maps chassis motion to the required relative foot velocity. There is no independent foot orientation target.

```python
from math import radians
from rigid import HOME, advance, matrix
from spatial import stance_rates6
from leg_frames import LEGS

V = (radians(0.4), radians(-0.3), radians(1), 4., 1., 0.5)
T_next = advance(HOME, V, 0.01)
print(matrix(T_next))
q = {leg: (0., 0., 0.) for leg in LEGS}
print(stance_rates6(q, V))  # instantaneous rad/s if all contacts are down
```

For future IMU integration keep an estimated pose separate from this reference. Convert bias-corrected gyro readings into chassis axes using the sensor mounting rotation. Feedback will produce a bounded correction. No sensors or physical feedback loop are included here.

### 4. Check the result

* `--estimates` uses the provisional knee [−35°, +70°] and ankle [−30°, +100°] intervals. Supply a Step 6 `--limits CSV` instead for calibrated limits. The planner never assumes a hip limit.
* Provide `--speed H K A` in deg/s and `--accel H K A` in deg/s² to lengthen the gait clock for a sampled rate constraint. Use `none` for unknown caps. Geometric targets stay fixed. The options `--min-margin`, `--min-sigma`, `--min-x` and `--ankle-margin` use mm, mm/rad, mm and degrees respectively.
* With no mass model, the reference COM is at the chassis origin. When a complete `--model JSON` is supplied, the support polygon and force balance use world-aligned axes. Contact reactions use the world vertical. Joint holding torques use the gravity direction Rᵀ e_z in B and the contact Jacobian. The optional model includes leg masses. These are quasi-static estimates. The floor is level and no slip is assumed.
* `--csv FILE` writes six rows per sample to a new path. The CSV includes R_WB in row-major order, position, actual planned body twist, angular acceleration, world origin velocity and acceleration, world and fixed-mount foot motion, joint angles and derivatives, and sampled checks. Use the timestamps because contact events add points. Unknown loads are blank. Failed checks withhold export.
* Tests compare the exponential against a matrix series, compare both planar limits with the previous planner, reconstruct world points by FK, check joint rates and accelerations by finite differences, and check gravitational torques from potential energy. Inputs for torque tests are synthetic. Sampled checks cannot certify continuous motion or hardware performance. No collision, terrain sensing, dynamic load, actuator tracking or slip detection model is included.

## Reading

Lynch and Park, *Modern Robotics*

* [§3.2.2 Angular velocities](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-2-2-angular-velocities/)
* [§3.3.1 Homogeneous transforms](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-3-1-homogeneous-transformation-matrices/)
* [§3.3.2 Twists and adjoints](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-3-2-twists-part-2-of-2/)
* [§3.3.3 Exponential coordinates](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-3-3-exponential-coordinates-of-rigid-body-motion/)
* [§5.1.2 Body Jacobian](https://modernrobotics.northwestern.edu/nu-gm-book-resource/5-1-2-body-jacobian/)
