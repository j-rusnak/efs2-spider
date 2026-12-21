# Spider Robot · Step 10

> Run commands from [`step13/`](../step13/). This guide describes an earlier stage of the build. Follow the [current setup](../README.md) for the assembled robot.

## Body velocity and directional control

Give the planner a velocity in mm/s and a yaw rate in degrees/s. It computes the pose of the body, the six world footprints and all 18 joint trajectories with Step 9's checks. The solver is offline and uses Python 3.6+ standard-library modules. The Step 10 planar planner sends no PWM commands. An optional controller monitor reads Linux input using python-evdev.

### Try three cases


```sh
python3 step10.py --test
python3 step10.py --velocity 5 0 1 --estimates
python3 step10.py --velocity 5 0 1 --frame world --estimates
python3 step10.py --velocity 0 0 1 --from-rest --estimates --csv pivot.csv
```

The first two motion commands ask for 5 mm/s along +X and a simultaneous 1°/s left turn. In body mode +X rotates with the robot. After 6 s the chassis is at (29.945, 1.569) mm with 6° yaw. In world mode the same input ends at (30, 0) mm with the same yaw. The last command includes one startup and one stopping cycle. It rotates the chassis by 12° in place, starting and ending with the feet at their nominal positions relative to the chassis.

The default demonstration uses the paired ripple gait, 0.70 duty factor, 20 mm lift and 6 s per cycle. The estimated knee and ankle bounds are opt-in. The no-input command is standstill. All scale factors are editable. No example value is a measured operating limit.

### File guide

* `direction.py` contains the command mapping, SE(2) integration, world and body paths, a stateful foot target helper and the call to the Step 9 planner.
* `step10.py` contains the CLI, input monitor and text report. `test_direction.py` verifies the geometry and input mapping. All earlier tests are included.
* `examples/left_turn.txt` and `examples/left_turn.csv` record one already-moving cycle with the body-relative command (5,0,1). `examples/world_forward.txt` shows the world-relative comparison. Distances in the reports are the horizontal separations of two anchors for the same foot.
* `examples/steering.csv` describes a complete start, left curve, change of direction and stop. `examples/steering.txt` is its report. Run `python3 step10.py --route examples/steering.csv --estimates --csv path.csv` to generate all samples.
* See [Step 9](STEP9.md) for the gait planner. Run `python3 step9.py --gait all --estimates` for a comparison.

## Coordinates and equations

Use +X forward, +Y left, +Z up, yaw ψ counterclockwise from above. The Python API uses radians. The CLI and example CSVs use degrees. World coordinates start at the body origin. The body starts with the supplied heading, zero by default. The ground plane is at the neutral foot height. The command order is (Vx,Vy,ω). The model's six-component body twist, in the order used by Lynch and Park, is (0,0,ω,Vx,Vy,0).

Write R = Rz(ψ). World and body denote the axes of the **translation** request. Yaw always means the chassis yaw rate. In body mode the world velocity of the origin is R V. In world mode it is the fixed requested V, so the body-relative input is Rᵀ V at the current heading. The planner uses predicted heading. A real field-oriented controller needs a heading estimate at each tick.

### Held commands

For a constant body velocity during time dt set θ = ω dt, A = sin(θ)/ω and B = 2 sin²(θ/2)/ω. Use A = dt and B = 0 at zero yaw rate. The half-angle B avoids subtracting nearly equal floating-point numbers. Add R [A Vx − B Vy, B Vx + A Vy, 0] to the world origin and θ to yaw. This is the exact planar rigid motion over that interval. With a constant world velocity instead, simply add dt V to the origin. At rest the chassis stays fixed.

The instantaneous velocity of a point (X,Y) fixed on the body is (Vx−ωY,Vy+ωX) in body axes. A stationary world foot therefore has relative body velocity (−Vx+ωY,−Vy−ωX). This uses the actual position of the foot. For ω ≠ 0 the instantaneous center is (−Vy/ω,Vx/ω). Holding a constant body command keeps that center fixed in the world. If the robot is moving and ω = 0 the center is at infinity.

For constant body motion the neutral foot locations move on circles about that center. At a cycle period P the horizontal distance between one foot's consecutive anchors is twice its radius times |sin(ωP/2)|. The function chord uses an equivalent sinc form valid through the straight-line limit. During a steady left curve the right side usually takes the longer steps. For the default test the LM distance is 7.379 mm and the RM distance is 52.598 mm. Both use exactly 1.8 s of swing.

### From predicted pose to gait

Let Aᵢ(t) = r_B(t) + R(t) p_N,i, the nominal body-frame foot transformed to the ground frame. p_N,i comes from the neutral joint angles and each hip mount. With lift-off time tₗ, duty β and period P,

```text
swing time                 Tsw = (1−β)P
touchdown time             t_d = tₗ + Tsw
midpoint of next stance    t_m = t_d + βP/2
next world anchor          p₊ = Aᵢ(t_m)
prior periodic anchor      p₋ = Aᵢ(tₗ − βP/2)
```

For a fixed command or a known route, the prior touchdown and the start of the next swing coincide. Keep a planted foot at p₊. During swing, interpolate between p₋ and p₊ with the Step 8 horizontal and lift profiles. A full start and stop overrides the first and last anchors with the nominal standing locations. Neither the chassis nor the foot is forced to pause at every group change.

To recover the foot in the fixed leg frame, calculate Rz(−αᵢ)[Rᵀ(p_W − r_B) − bᵢ]. Feed the result to the existing inverse kinematics. The Step 8 derivatives include the motion of the reference frame. The Step 9 gait includes both one-sided contact sets, gravity and holding torques if the robot model is provided.

### Joystick input

Left stick X and Y and right stick X are normalized so positive device values point right or down. Use the measured low, center and high of each axis. Divide by the travel on the appropriate side of center and clamp the result to [−1,1]. Translation direction in the selected command axes is (−LY,−LX), positive yaw is −RX. If the stick magnitude is m, the gain is clamp((m−dead)/(1−dead),0,1). Multiply the unit direction by this gain and the chosen speed scale. Thus a diagonal request never exceeds the translation scale. Right-stick yaw has its own one-dimensional dead zone.

```sh
python3 step10.py --sticks 0 -1 -1 --max-speed 5 --max-turn 1 --estimates
python3 step10.py --sticks 0 -1 0 --frame world --heading 90 --estimates
python3 step10.py --monitor-pad /dev/input/event2
```

The first offline stick example duplicates the body-relative left curve. In the second the robot faces world +Y. World +X lies to the robot's right, so it commands −Y in B. The monitor only prints axes and instantaneous velocity requests at about 10 Hz until Ctrl+C. It uses the supplied fixed heading for conversion and never drives a gait. It expects Linux python-evdev and a readable gamepad node. The node may change between connections. To identify it on an older evdev installation, use the path returned by list_devices directly.

```sh
python3 -c "import evdev; print([(p, evdev.InputDevice(p).name) for p in evdev.list_devices()])"
```

Check stick signs and verify that only the right stick controls yaw. The default turn input is ABS_RX. Older drivers may need a different --turn-axis. Use --centers LX LY RX in raw units if the midpoints reported by the device are inaccurate. Use --dead for the dead zone, default 0.12. The monitor accepts the same --max-speed and --max-turn as --sticks. These scales only affect stick input. Direct velocity requests are explicit.

### Changing direction

The two planning cases use different information.

1. For a **known route**, give a CSV with header `cycle,vx_mm_s,vy_mm_s,yaw_deg_s`. Provide strictly increasing cycle counts, starting at 0 and ending at an integer of at least 2. The first and last requests must be zero. Between rows the requested velocity changes according to the quintic s(u). Its integral is F(u) = 2.5u⁴ − 3u⁵ + u⁶. Yaw and world-mode position use this integral. For varying body commands we integrate the rotated translation by Gauss–Legendre quadrature. The program evaluates the same curve for the body and for future anchors. The clock continues through an interior zero-speed interval, so a nontrivial route may march in place during a pause.
2. For **unpredictable stick changes**, direction.Contacts holds the actual current stance anchors. Call lift once per group at its scheduled time. It predicts the midpoint of the coming stance by holding the current request constant, then preserves the selected destination until touchdown. Update the body pose independently with advance. Call at(t) for the desired world motion of every foot. The helper never moves a planted anchor to match a new stick position. It is a reference generator. It does not verify changing live commands, detect unexpected contact, or send joint commands. Stopping should finish the active swing and bring each group back to neutral. Abruptly replacing the first frame of one plan with another would move planted feet.

In a future live loop, slew(previous, requested, dt, max_accel, max_yaw_accel) bounds the change in translation command by max_accel·dt in vector magnitude, and yaw by max_yaw_accel·dt. This bounds changes in command components. Centripetal acceleration and joint tracking still need separate checks. Treat a stick release, a lost controller and an emergency stop as separate control conditions in hardware integration.

## Checks and interpretation

| Option | Meaning |
| --- | --- |
| --velocity VX VY YAW | Direct translation and rotation request. CLI angular rates use deg/s. |
| --frame body or world | Translation axes. The default is body. |
| --heading DEG | Initial heading. The simulated yaw evolves during a plan. |
| --gait wave, ripple or tripod | Default ripple. Step 9 controls group membership and offsets. |
| --period S, --cycles N, --from-rest | Requested period, number of cruise cycles and optional one-cycle acceleration and deceleration ramps. A route defines its own ramps and duration. |
| --lift MM, --duty BETA, --slices N | Maximum clearance, stance fraction and even intervals per swing, at least 8. |
| --estimates or --limits CSV | Opt in to k from −35° to +70° and a from −30° to +100° or give the Step 6 file. The mount-specific hip caps also apply. |
| --speed H K A, --accel H K A | Joint output cap magnitudes in deg/s and deg/s². Use none for unknown axes. |
| --model JSON or --com-xy X Y | Completed Step 7.5 component model or a fixed COM projection in body coordinates. Default is centered. |
| --min-margin, --min-sigma, --min-x, --ankle-margin | Minimum support margin in mm, smallest singular value in mm/rad, minimum x_EE in mm and minimum angular separation from ankle singularities in degrees. |
| --csv FILE | New output path for one plan with no detected violations. Output cannot overwrite another file. |

The solver sets the body-frame input per cycle to P(Vx,Vy,ω) for a direct body command. If a joint rate or acceleration limit requires a longer period P_actual, all commands are slowed together by P/P_actual. This preserves the path and turn radius. Example synthetic test with a 25°/s ankle cap

```sh
python3 step10.py --velocity 5 0 1 --speed none none 25 --estimates
```

The period increases from 6 s to about 8.328 s. The planned cruise is about 3.602 mm/s and 0.720°/s. The final pose remains identical. Time scaling cannot repair a geometric violation. Change the stride per cycle, height or stance if a travel limit is exceeded. A world-relative translation combined with yaw need not have repeating joint angles. Plan the full duration instead of replaying the first cycle.

The output CSV has six rows per instant. The body velocities are world components. Use the timestamp column because the grid includes switch and route times. Each row contains a foot's world and mount motion, h/k/a angles, rates, accelerations, singularity diagnostics and static load information. The role is the scheduled contact state. Unknown absolute loads and torques are blank. Read prior_margin_mm for the earlier contact set at a change. The reports use both sides when calculating the minimum support margin.

Exit 0 means that all enabled sampled checks passed. Exit 1 identifies a flagged path. Exit 2 signals invalid arguments, IK or singularity failure, or file and device errors. Sampling can miss extrema. No collision, terrain, inertial torque, slip, sensor fusion, latency or tracking model is included. The offline test suite uses synthetic controller samples and independent integration checks. Hardware calibration and validation remain separate.

## Reading

* Lynch and Park, *Modern Robotics*, [§3.3.1 transformations](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-3-1-homogeneous-transformation-matrices/), [§3.3.2 twists](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-3-2-twists-part-1-of-2/) and [§3.3.3 integration](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-3-3-exponential-coordinates-of-rigid-body-motion/).
* [§12.1.6 planar centers of rotation](https://modernrobotics.northwestern.edu/nu-gm-book-resource/12-1-6-planar-graphical-methods-part-1-of-2/) and [§13.4 odometry](https://modernrobotics.northwestern.edu/nu-gm-book-resource/13-4-odometry/). Chapter 13 concerns wheels. We reuse the chassis geometry for planning, with leg encoders and state estimation outside this step.
* [Linux gamepad axis conventions](https://cdn.kernel.org/doc/html/latest/input/gamepad.html) and [python-evdev input API](https://python-evdev.readthedocs.io/en/latest/apidoc.html).
