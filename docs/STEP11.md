# Step 11 · Estimating tilt and leveling the spider robot

> Run commands from [`step13/`](../step13/). This guide describes an earlier stage of the build. Follow the [current setup](../README.md) for the assembled robot.

The leveler uses the MPU-6050 to estimate the direction of up in the body frame. It corrects tilt while allowing a requested turn. The walking example uses Step 10's six-DOF motion and the existing h, k, a inverse kinematics. Everything runs offline except the separate, optional IMU logger. The Step 11 scripts do not write to the PCA9685. For outputs and stop behavior see [Step 12](STEP12.md).

## First run

Run these commands with Python 3.6 or later. No additional dependencies are needed for simulation or replay.

```sh
python3 step11.py --demo level --estimates
python3 step11.py --demo walk --estimates --csv walk11.csv
python3 step11.py --demo drift
python3 step11.py --demo pulse
python3 step11.py --replay examples/imu_level.csv --csv replay11.csv
python3 step11.py --test
```

Run the earlier tools from `step13` using `python3 .` with a subcommand such as `gait`, `swing` or `workspace`.

### What to look for

| Example | What it exercises |
| --- | --- |
| level | Initial +5° roll and −3° pitch. All feet stay planted. Compare the estimated roll, pitch, combined tilt error and left/right knee angles. |
| walk | Step 10 paired ripple with one cycle each for startup, cruise and stopping. Cruise is 5 mm/s forward with a 1°/s left turn. A simulated angular-rate disturbance acts from 6.0 to 6.4 s. |
| drift | A stationary level robot gets a residual sensor Z bias after calibration. At the demo sensitivity the requested 0.1°/s rounds to 13 counts. Tilt stays level while the heading drifts. |
| pulse | A synthetic 0.70 g horizontal pulse from 1.0 to 1.25 s causes the accelerometer weight to drop to zero. The orientation is propagated by the gyro during this interval. |
| replay | Reconstructs an orientation and a proposed tilt correction from raw counts. An IMU file alone cannot identify stance contacts, measured joint angles, body height or world foot positions. |

The level and walk simulations contain an idealized, first-order angular-rate response. At each interval the simulated angular velocity moves a fraction 1−exp(−dt/τ) toward the rate request plus the imposed disturbance. The default τ is 0.08 s. The sensor simulation uses a centered IMU, a fixed startup gyro bias, integer quantization and known sample times. Translation follows the planned path. Foot constraints are imposed by kinematics. There is no model of PWM, servo torque, compliance, slipping, collisions, contact detection, electrical noise or ground impact. These examples check the mathematics and signs. Their settling times and gains are not hardware performance specifications.

## Parameters and experiments

The terminal uses degrees, mm and seconds. Python uses radians, mm and seconds. Specific force is expressed in multiples of g. The frame convention is body X forward, Y left, Z up. Positive roll raises the left side. Positive pitch lowers the front. Positive yaw turns left viewed from above.

```sh
python3 step11.py --demo level --start 0 0 --ground-offsets 0 0 8 0 0 0 --estimates
python3 step11.py --demo level --kt 0
python3 step11.py --demo level --start 4 -2 --target 1 0 --kt 2 --cap 8 --estimates
python3 step11.py --demo level --mount 0 0 90 --raw-out rotated.csv
python3 step11.py --replay rotated.csv --mount 0 0 90
python3 step11.py --demo drift --drift 0.2 --seconds 30
```

| Option | Interpretation |
| --- | --- |
| --start R P, --target R P | Starting simulated tilt and desired tilt, degrees. Walk eases the target in and out over the startup and braking cycles. |
| --ground-offsets LF RF LM RM LR RR | Known world contact height offsets in mm in the planted level simulation. The 8 mm example places LM on a raised horizontal pad. Each foot remains fixed at its assigned height. The reported margin uses a horizontal projection and vertical forces only. It cannot certify arbitrary terrain contacts. |
| --kt | Physical correction gain in 1/s. Set to zero to disable tilt feedback in the model. |
| --kf | Gravity correction gain in 1/s. Set to zero to propagate by gyro alone after initialization. |
| --cap | Maximum magnitude of the additional tilt rate, deg/s. It does not limit the steering rate. |
| --hz, --seconds, --lag | Demo sampling frequency, time after initial calibration, angular response time. Walk uses a fixed 18 s interval. |
| --cal-time, --max-dt | Stationary calibration time and largest accepted timestamp gap in s. Defaults 2 and 0.1. |
| --heading | Assigned initial yaw in degrees. Gravity cannot determine this value. |
| --mount R P Y | Sensor-to-body rotation R_BI = Rz(Y) Ry(P) Rx(R), degrees. Default aligned axes. |
| --align LEVEL NOSE_UP | Compute R_BI from two raw IMU recordings. The recordings must use the same rigid mount as the data being processed. |
| --accel-offset X Y Z, --accel-gain X Y Z | Optional per-sensor-axis offset in g and multiplicative correction after subtraction. Defaults zero and one. These also apply to the alignment files. |
| --estimates, --limits CSV | Opt into provisional knee and ankle ranges, or use calibrated Step 6 limits. The mount-specific hip caps also apply. |
| --speed H K A, --accel H K A | Optional sampled joint request caps in deg/s and deg/s². Use none where unknown. These checks flag a failed trial, with no automatic retiming of the feedback loop. |
| --min-sigma | Sampled lower bound on the leg point Jacobian's smallest singular value in mm/rad. |
| --csv, --raw-out | New output paths only. The latter saves synthetic counts suitable for replay. |

The estimator and controller gains both default to 2 per second for the demonstrations. They affect different parts of the system and have no reason to be equal after identification. The tilt feedback cap defaults to 10°/s. In a real loop validate signs, sample times, joint speeds, servo response, support and travel margins on the assembled mechanism before selecting limits. These simulations do not establish safe hardware settings.

## IMU-only recording on the Jetson

This section is optional. Step 11 does not require the legs or servo supply to be connected. For physical recording use the Linux I²C bus to which your MPU-6050 is actually attached. Only the logger needs the Python package smbus2 or smbus. Example commands below assume bus 1 and device address 0x68. Use 0x69 if that is the actual device address. Run from the extracted directory.

```sh
python3 imu_log11.py level.csv --bus 1 --address 0x68 --seconds 4
python3 imu_log11.py nose_up.csv --bus 1 --address 0x68 --seconds 4
python3 imu_log11.py tilt.csv --bus 1 --address 0x68 --seconds 12
python3 step11.py --replay tilt.csv --align level.csv nose_up.csv --csv attitude.csv
```

* The logger first checks WHO_AM_I, active axes, configuration and rates. It reads the actual full-scale selectors and timestamps a 14-byte burst using the host monotonic clock. This simple polling logger does not use the FIFO or hardware timestamps. Missing samples and latency remain possible. Do not change the sensor configuration during capture.
* Logging is read-only by default. If the sensor reports sleep mode, the optional `--wake` flag temporarily clears its sleep bit after checking identity. The logger attempts to restore the original power register on normal exit or a handled interruption. No range or sampling settings are changed. The logger uses new filenames and checks for clipping.
* Keep the chassis fully still during each alignment recording. In the first pose hold the body level. In the second raise the front by more than 5° with zero roll, for example 15–25°. The exact amount is unnecessary. Keep the IMU fixed to the body. A sideways slope in the second pose gives the wrong mounting yaw.
* For tilt.csv start stationary for at least the first two seconds, then tilt gently in one direction at a time. The initial pose can have nonzero roll and pitch. Positive left-side-up roll should give a negative X correction. Positive nose-down pitch should give a negative Y correction. The first pose is used to estimate gyro offset, so constant rotation during startup will contaminate the estimate.
* In a two-pose mount fit the measured level up vector gives the sensor coordinates of body +Z. The part of the nose-up measurement perpendicular to that Z points along body +X. Then Y = Z × X. These three unit directions form the rows of R_BI. This method determines the sensor orientation relative to the chassis. Absolute world yaw remains unobservable.
* A single stationary pose cannot identify all three accelerometer biases. If sensor-axis +1 g and −1 g readings are available in nominal g units, each axis bias is half their sum and its correction gain is 2 divided by their difference. Recheck calibration after a major temperature change.

## Raw data and outputs

CSV header for input logs

```text
time_s,ax,ay,az,gx,gy,gz,accel_range_g,gyro_range_dps
```

Use strictly increasing seconds, signed 16-bit integer counts and positive full-scale settings from the device. Counts at either rail and changed ranges are rejected. The first calibration interval needs at least ten samples and another sample for replay. A gap above the configured bound or a failed calibration stops analysis. Startup motion checks cannot distinguish every slow rotation from a constant bias. For this upright walking application the leveling law rejects a tilt error of 90° or more.

The analysis file has one row per timestamp. Time zero is the last calibration sample. It includes force magnitude and confidence, tilt error, estimated and requested ZYX angles, simulation truth if available, bias-corrected gyro readings, the tilt-only rate correction and the combined angular request. Euler yaw is wrapped at ±180°. For six-leg simulations it also includes scheduled support legs, a centered static margin, minimum singular value, joint positions from the estimated orientation, instantaneous requested rates and one-interval IK position previews. The final sample has no future target. Feedforward and feedback rates can differ from the actual simulated response. The position preview is a geometric calculation, not a measured position or a PWM setting.

## How the modules fit together

1. **attitude11.py** converts counts, averages still gyro readings, transforms into the body frame and initializes roll and pitch from the measured up direction. Each observation predicts R with a gyro exponential, then applies a gravity correction. The innovation is measured up × predicted up. Its weight decreases linearly from 1 at 0.04 g norm error to 0 at 0.18 g. This is a heuristic. Sustained acceleration can mimic gravity even at an accepted magnitude.
2. **balance11.py** computes the desired up × estimated up error. Its correction is perpendicular to the vertical. A pure turn uses yaw rate times estimated up. For a moving tilt reference the shortest rotation from desired up to estimated up transports the desired angular feedforward. There is no absolute compass controller. Position commands and IMU state are kept separate.
3. **simulate11.py** uses Step 10 body and foot paths, updates the virtual sensor, computes the corrected angular-first twist and evaluates six Jacobians and IK solutions. The centered support polygon is only a geometric check. Step 10's component model and torque checks remain available separately.
4. **balance11.support_height** accepts a map of measured h,k,a and a map of known world contact heights for confirmed stance legs. Each leg proposes Z = ground Z − estimated up · FK(q). The function returns the weighted mean and maximum disagreement. The optional height correction is separately bounded. In the absence of measured joints and confirmed contacts, these functions are left out of the feedback loop. A model using commanded angles alone cannot independently measure height.
5. **balance11.preview** predicts a one-step pose from the estimated pose and commanded twist. Keep stance anchors stationary and supply the future world swing samples. A change of estimate should come from the observer and any trusted independent position measurements. Feeding the requested twist back as if it had been measured would conceal tracking errors.

## Reading

* Lynch and Park, *Modern Robotics*, [§3.2.2](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-2-2-angular-velocities/), [§3.2.3](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-2-3-exponential-coordinates-of-rotation-part-2-of-2/) and [§3.3.3](https://modernrobotics.northwestern.edu/nu-gm-book-resource/3-3-3-exponential-coordinates-of-rigid-body-motion/) cover the motion representation.
* [§11.2.1](https://modernrobotics.northwestern.edu/nu-gm-book-resource/11-2-1-error-response/) covers error response. [§11.3, Part 3](https://modernrobotics.northwestern.edu/nu-gm-book-resource/11-3-motion-control-with-velocity-inputs-part-3-of-3/) develops task-space velocity feedback. This project regulates tilt with a proportional rate correction and commanded feedforward.
* [MPU-6000/MPU-6050 register map](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map.pdf), especially §§4.17 and 4.19, covers the measurement registers and sensitivities.
* Mahony, Hamel and Pflimlin, [Nonlinear Complementary Filters on the Special Orthogonal Group](https://doi.org/10.1109/TAC.2008.923738), 2008. This implementation uses a discrete gravity-only correction and a still-start bias estimate.
* Analog Devices, [AN-1057](https://www.analog.com/en/resources/app-notes/2020/07/22/16/49/an-1057.html), on the limitations of accelerometer inclination sensing.
