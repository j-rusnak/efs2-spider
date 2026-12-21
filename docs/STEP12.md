# Spider Robot · Step 12

> Run commands from [`step13/`](../step13/). This guide describes an earlier stage of the build. Follow the [current setup](../README.md) for the assembled robot.

**Start with the simulated controller.** It runs the entire position calculation for six legs. The separate bench mode operates on one knee and ankle with the hip fixed at zero. Both work while the hip assemblies are unfinished. Neither requires installed servo libraries.

```sh
python3 step12.py --demo --estimates
python3 step12.py --test
```

The target is Python 3.6 or newer. Offline modes use the standard library. Only live inputs use Linux evdev and only I²C modes need smbus2 or smbus. The examples assume Linux event2, I²C bus 1, an MPU-6050 at 0x68 and a dedicated PCA9685 at 0x40. Confirm those on your own machine. The address of an additional board depends on its physical address jumpers.

## Choose a test

| Goal | Command after python3 step12.py |
|---|---|
| Simulate the entire controller with provisional k and a bounds | `--demo --estimates --csv walk.csv` |
| Simulate only a knee and ankle | `--demo --bench RM --estimates --csv pair.csv` |
| Test a different gait in world drive | `--demo --gait wave --frame world --estimates` |
| Run integration tests including fake I²C and gamepad devices | `--test` |
| Include the numerical tests from Steps 6–11 | `--test-all` |
| List input nodes without relying on InputDevice.path | `--list-inputs` |
| Preview the gamepad with just k and a, no IMU or PWM | `--monitor --device /dev/input/event2 --bench RM --estimates` |
| Preview the entire loop with real IMU and controller, no PWM | `--monitor --bus 1 --device /dev/input/event2 --estimates --seconds 60 --csv live.csv` |
| Read the board mode and frequency divider without changing them | `--board 0x40 --bus 1` |
| Print switches and units | `--help` |

CSV outputs must be new paths. The included examples/control12.csv and examples/bench12.csv show the two simulations. The associated TXT summaries contain timings on the development computer. The subcommands for `python3 .` include imu, drive, planar, gait, swing, statics, jacobian and workspace. The older guides describe their own step only.

**RM labels an example fixture.** If the assembled pair belongs elsewhere, use its actual leg name and create the corresponding template. For a fixture the planar geometry is the same on all six legs. Use the angle convention on your whiteboard. Positive k raises the ankle near zero and positive a sends the toe outward.

## First live check with servo power isolated

1. Identify the input path. Verify that right and down produce positive raw stick axes. If the kernel maps the right stick differently, inspect the reported axes and set `--right-axes ABS_Z ABS_RZ` only if that is the measured mapping. Old evdev without absinfo() uses capabilities instead.
2. Start the two-joint monitor. Center the sticks and release L1, then hold L1 with the sticks still centered. The first computed angles should be zero. Moving the left stick up should increase k. Let the stick return to center. Release L1 to terminate. These are calculated references.
3. Run the full monitor. Keep the IMU still for startup bias estimation, about two seconds. The body axes are +X forward, +Y left, +Z up. If sleep is reported, `--wake` can temporarily wake this IMU, restoring the sleep register on ordinary exit. By default the monitor makes no device writes.
4. Start near level. With L1 held and both sticks centered, gently raise the left side. Expect positive measured roll, a negative X correction, LM k increasing and RM k decreasing near neutral. Lowering the nose should give positive pitch and a negative Y correction. Inspect these signs in the log. A fixed IMU on a test stand cannot respond to the leg commands, so the commanded pose can reach its tilt bound while the physical tilt remains unchanged.
5. Center the sticks while still holding L1 for a normal walking stop. Wait for STAND and six scheduled contacts. Releasing L1, Circle, Ctrl+C, a fault or reaching the time limit ends the run. This is an immediate software stop, including when a foot is airborne. There is no automatic restart.

### Default controls

| DualSense input | Whole robot | Bench |
|---|---|---|
| L1 | Hold to enable after a centered release | Same |
| Left stick up / left | Forward / left | Up / inward. Right moves outward |
| Right stick left | Turn left | Ignored |
| Right stick up | Raise the chassis | Ignored |
| Hold R1, left stick left / up | Raise left side / lower nose while decelerating horizontal motion | R1 has no pose function |
| Circle | Stop | Stop |

The monitor defaults to 30 seconds including the wait for L1. The operator should leave enough time for a normal stop. USB gamepads are required for physical output in this implementation. A poll error, device removal or SYN_DROPPED stops the loop. Linux exposes the last state even with no new events. A cached stuck state, a hung process or an unresponsive bus cannot be ruled out by software polling.

## Measurements before PWM

Use a supported fixture and independently switchable actuator power. Verify **positional** response and holding for every servo. A continuous-rotation speed servo is incompatible with this angle map. Start at the drawing's physical zero. The first enabled pulse requests that angle immediately. The Jetson has no absolute position reading at startup.

Use one row per channel in bench_RM.csv or servos18.csv. The files intentionally contain only labels. Make a new file with `python3 step12.py --template measured.csv --bench RM`, omitting the bench argument for all 18. Never use a test fixture's numbers as real calibration.

| Columns | Enter |
|---|---|
| leg, joint | LF, RF, LM, RM, LR, RR and h, k or a. Bench mode uses just k and a |
| address, channel | Actual 7-bit address such as 0x40 and a distinct output from 0 through 15 |
| prescale | Decimal integer read from the board at calibration using the board inspection command |
| min_deg, tick_min_angle | A measured negative angle inside usable travel, then the tick width at that angle |
| tick_zero | Width that holds this joint at the physical drawing zero |
| max_deg, tick_max_angle | A measured positive angle inside usable travel, then its tick width |
| max_deg_s, max_deg_s2 | Guarded magnitudes for sampled position-reference speed and acceleration |

Use the same driver and clock setting as the calibration. Start by verifying the previous 327-tick observation only on the channel where it was observed. Center alone cannot establish direction or angular scale. Smaller usable spans are appropriate for first tests. The measured endpoints must include any desired mechanical clearance. Interpolation in the map assumes a linear response on each side of zero. Verify intermediate angles. Bare tick commands and commanded angles do not measure the physical joint angle or load.

For a negative or positive endpoint (q_s,n_s) and zero width n0, the code computes

```text
n(q) = round(n0 + (n_s - n0) q / q_s)
```

Both monotonically increasing and decreasing calibrations work. The file reader rejects missing rows, duplicate physical outputs, inconsistent dividers on a board, a reversed slope within a row, or out-of-range values. A separate Step 6 file via --limits adds tighter travel bounds. The optional --estimates switch only supplies the provisional knee −35° to +70° and ankle −30° to +100° limits in nonpowered modes. The hip bounds remain unknown. The inverse kinematics uses the branch connected to zero and guards its singularities even where a measured angle range extends beyond that branch.

Check without opening a device and then preview with the controller.

```sh
python3 step12.py --check --bench RM --cal measured.csv
python3 step12.py --demo --bench RM --cal measured.csv --csv checked.csv
python3 step12.py --monitor --bench RM --cal measured.csv --device /dev/input/event2 --csv preview.csv
```

## Dedicated PCA9685 outputs

One 16-output board covers the two-joint test. All 18 servos need additional outputs. A possible second PCA9685, if configured at a different address, can hold the remaining channels. Both must be on the specified bus. A 9+9 split is possible. The software accepts any unique mapping on dedicated internal-clock boards between addresses 0x40 and 0x67. Do not share these drivers with unrelated outputs. The driver takes over their mode registers and disables unused channels.

The physical PWM period is distinct from the control-loop period. For oscillator frequency f_osc and register PRE_SCALE = P the PWM frequency is f_osc / (4096 (P+1)). Given a pulse width in seconds, its ideal tick width is round(4096 f_PWM times width). Tick calibration bypasses nominal oscillator assumptions provided that the hardware and clock settings are unchanged.

Board inspection is read-only. If a dedicated board needs initial setup or recovery, physically disconnect actuator power. With the correct address and your chosen calibration divider, use the following syntax. Replace the uppercase placeholders. Preparing a board changes registers and disables all channels. It requires no other application to control the board. The PCA9685 lacks a unique identity register. Confirm the device first.

```sh
python3 step12.py --board ADDRESS --bus BUS --prepare PRESCALE --power-disconnected
```

Verify the actual signal frequency and three calibration points independently. After a board power cycle, verify the divider again. The powered loop refuses to take over a board with any active channel, the wrong divider, external clock, sleep mode or an unexpected MODE2. It requires all outputs initially FULL_OFF. A disabled external output switch alone does not set those register bits.

Only after the fixture is physically supported, the joints are already at their calibrated zero, the actual map and signals are verified, and an independent power cutoff is available, the explicit bench invocation is

```sh
python3 step12.py --monitor --bench RM --device /dev/input/event2 --bus 1 --cal measured.csv --write-pwm --supported
```

The full supported controller uses the same options without --bench RM, with a complete 18-row measured file and a working IMU. Confirm the geometry and mount locations in spider_math_hip.py against the actual assembly. Keep the body mechanically supported throughout powered commissioning. Releasing L1 or a handled fault requests FULL_OFF for every addressed board. This can remove holding torque and allow a robot to fall. Some servos may retain their last position. There is no independent watchdog in this package. Power loss to the Jetson, a bus fault, forced process termination or a stalled application may leave old outputs active. Use a separate physical cutoff independent of this loop.

The code validates the whole position frame before encoding any output. The I²C adapter writes blocks of up to eight channels. Blocks and boards are sequential, so a hardware failure can leave a partial update. The cleanup requests FULL_OFF on every initialized board, even after a partial transfer. A failed write cannot guarantee the actual output state.

## How the calculation works

1. On the full robot, the Step 11 observer estimates R_WB at the IMU timestamp. R_BI = I. The fixed translation p_BI is optional via --imu-mm X Y Z in body millimeters. With no offset supplied, acceleration compensation is off. With a known displacement the observer subtracts [alpha × p_BI + omega × (omega × p_BI)] / 9806.65 from the specific force in g. Angular acceleration uses a filtered gyro difference with a 60 ms time constant. This still leaves acceleration of the body origin, and gyro-only yaw drifts.
2. The common clock targets 50 Hz, with measured intervals for feedback, slew limits and finite differences. A nonpositive active interval or one above 40 ms stops the run. A late wake by a full period, stale update, missed output deadline, implausible startup, excessive tilt or failed geometry check also stops it. The timing of Linux, Python, USB and I²C is best effort. Host midpoint timestamps cannot verify IMU conversion freshness. A newly read register may repeat the same sensor conversion.
3. The normalized stick map removes a radial dead zone and limits translation to a disk. Positive turn is left. Body mode uses horizontal forward/left axes. For world mode the estimated yaw rotates world inputs into heading axes. The planned horizontal translation integrates the planar Step 10 arc. Height is a smoothed position request with a rate limit. Absolute position and ground height are unobserved.
4. Preserve the measured rotation and the commanded rotation separately. The Step 11 tilt law requests a rate k_t (u_d × u_hat) with bounded magnitude. Q is the shortest rotation from estimated up to planned up. The reference increment uses R_c_next = Rz(yaw_rate dt) R_c exp([Q omega_corr] dt), projected to a maximum tilt cone. Starting from drawing zero, this accumulates position corrections for position servos. It never overwrites the sensor estimate. The command twist in the CSV uses the rotation increment and finite displacement expressed in the new reference axes. Large persistent tilt can exhaust the available correction.
5. For gait period P, stance fraction beta and m groups, a new group lifts at most once every P/m. Swing lasts (1-beta)P. At lift-off, predict the horizontal footprint at P(1-beta/2) seconds ahead, holding the current command. The destination stays fixed until touchdown. Use the Step 8 smooth interpolation and lift shape. With centered sticks the loop brakes, finishes the open swing and holds the resulting footprint. It does not drag the feet back to neutral.
6. Convert each world target y to R_c^T(y − r_c), remove the hip mount, solve IK, check reach and reconstruct by FK. Enforce the point Jacobian singular-value margin and the projected static margin with the center of mass assumed at the chassis origin. On the bench solve just the two-dimensional IK with hip fixed and bounded foot displacement. Bench sigma is the full-leg geometry diagnostic with h fixed at zero.
7. For each accepted reference use v[n] = (q[n] − q[n−1])/dt[n] and a[n] = 2(v[n] − v[n−1])/(dt[n] + dt[n−1]). These are sampled, unquantized references. The discrete PWM signal and actual joint response can differ. Calibration limits reject a complete frame if any joint fails. There is no independent clipping of joint angles.

## Interpreting the simulation

The script walks forward, adds a left turn, injects a roll and pitch rate disturbance at 3.0–3.4 s, centers the sticks at 7.5 s, then requests tilt and height from 10 to 12 s. It runs 16 simulated seconds from 0 to 16 inclusive. The virtual IMU uses quantized counts, startup bias, a first-order angular-rate response with 80 ms lag and a flat, no-slip contact model. The simulated chassis can end level while the commanded pose and knee angles remain offset to counter the disturbance. A CSV row is one control frame. Positions are in mm, displayed angles in degrees, angular twist rates in rad/s. Blank values mean unavailable, including PWM widths without a map. The last simulated sample is computed at 16 s. The actual elapsed runtime on the development host is unrelated to the robot's response.

The assumed center of mass, scheduled stance, smooth ground, model geometry and input gains are starting assumptions. No physical response, contact, torque, slip, collision, current draw or free-standing stability is certified. These programs support controlled bench testing.

## References

* Lynch and Park, *Modern Robotics*, [§3.3.3](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-3-3-exponential-coordinates-of-rigid-body-motion/), [§5.3](https://modernrobotics.northwestern.edu/nu-gm-book-resource/5-3-singularities/), Chapter 6, [§§9.1–9.2](https://modernrobotics.northwestern.edu/nu-gm-book-resource/9-1-and-9-2-point-to-point-trajectories-part-2-of-2/), [§11.3 part 3](https://modernrobotics.northwestern.edu/nu-gm-book-resource/11-3-motion-control-with-velocity-inputs-part-3-of-3/). The implementation adapts the velocity law to position references.
* [NXP PCA9685 data sheet](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf), §§7.3.1–7.3.5.
* [Linux input events](https://www.kernel.org/doc/html/latest/input/event-codes.html) and [gamepad mapping](https://docs.kernel.org/input/gamepad.html).
* [Rigid body point relations](https://mechref.engr.illinois.edu/dyn/rkg.html) for IMU displacement. See STEP11.md for the sensor documentation.
