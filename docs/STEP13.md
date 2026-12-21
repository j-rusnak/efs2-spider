# Step 13 · Calibrate and validate one leg

> Run commands from [`step13/`](../step13/). This guide describes an earlier stage of the build. Follow the [current setup](../README.md) for the assembled robot.

The current fixture has a fixed hip and two positional joints. All calculations use your whiteboard signs. Start with a supported unloaded assembly. Nothing in the Step 13 default run powers a servo. The supplied measurement files are blank. The trajectory is a calculated example.

## 1. Start without moving the leg

Run the following commands from `step13`. The offline tools use the Python 3.6+ standard library.

```sh
python3 step13.py path
python3 step13.py test
python3 step12.py --list-inputs
python3 step13.py read --bus 1 --address 0x40 --channels 1 2
```

Only the last two commands need the Jetson. The first hardware example assumes knee on 1 and ankle on 2. Confirm the wiring and the Linux bus. The last command only reads registers. It requires smbus2 or smbus. If a known position holds under your existing program, read the board while that program is holding steady. Save the actual divider and both tick widths. A sleeping or reset board may show its factory divider. FULL_OFF provides no valid start width. The board cannot report measured angles, output enable state or the true oscillator frequency.

Use a verified position-control servo and the same board, divider and electrical setup for every sample. A servo running continuously at a commanded pulse needs a different controller. A previous held center of 327 ticks is a useful observation on the original channel. Verify each physical joint separately. Do not assume equality between channels or reuse tester microseconds as board ticks.

## 2. Establish the drawing zero

Secure the mount in its design attitude with hip yaw fixed. The x axis points outward, to the left on the whiteboard, and z points upward. Reference a straight fixture line parallel to the design x axis. A decorative link edge might not join the actual pivot centers.

* k = 0 when the line K to A is horizontal and points outward. Positive k raises A.
* a = 0 when the line A to EE is perpendicular to K to A, on the downward branch. At k = 0, EE should be directly below A. Positive a rotates the lower link outward relative to that perpendicular.
* If the upper link is tilted, measure the lower link's absolute lean from downward toward outward. Subtract k to recover a. The measure command does this for you.

Mark K at the knee pivot, A at the ankle pivot, and EE at the same contact point used in CAD. Put a ruler or grid in the plane of motion. The hip does not have to be installed. Use projected side-view distances. The model in spider_math_hip.py has KA = 71.99 mm and A to EE = 123.96 mm. Check these two lengths against the physical pivot centers.

### Choose one measurement method per observation

**Photo.** Open measure.html locally in a browser on your laptop. Select the outward side, then open a square-on side photo. Mark K, a fixed reference X outward along the fixture's horizontal through K, A and EE. The reference mark must stay independent of the upper link. An independently measured K to X distance gives millimeters for the validation test. Avoid parallax, wide-angle distortion and camera movement. Pick the correct joint, role and actual tick value. Save the reading. Repeat for other photos, then download observations.csv before closing. The page keeps photos on the device. Transfer the CSV to the folder with step13.py. If recording via a phone, a helper or a fixed camera is preferable while another person holds the controller.

**Grid.** Set K to (0,0) or subtract its grid coordinates first. Use a common mm scale and positive z upward. Enter A and EE positions in the last four columns of samples.csv. Leave angle_deg blank. The following is the model's exact home pose expressed from K.

```sh
python3 step13.py measure --grid 71.99 0 71.99 -123.96
```

The equations are k = atan2(zA,xA) and a = wrap(atan2(xEE − xA, zA − zEE) − k). The grid reader rejects gross link-length inconsistencies greater than approximately 10 percent as an input check. This is not a precision tolerance.

**Angle gauge.** Enter an already measured signed joint angle under angle_deg, leaving the four position columns blank. If you only have two absolute link directions, use the following format. Here 12 and 7 are example measurements. The result is k = +12° and a = −5°.

```sh
python3 step13.py measure --links 12 7
```

## 3. Collect observations near home

Keep the fixture supported with the moving area clear and use a separate physical servo-power cutoff. Operate one joint at a time with the other held at a verified position. Work well inside travel. Stop at any sign of binding, buzzing, heating or loss of position. Avoid searching for hard stops. Attribute a tick only to the channel you actually measured.

Use your existing verified positioning tool or the optional manual jog below. A coarse safe interval on both sides of zero is enough. For a 5 mm test the model calls for k between about −0.081° and +3.983° and a between −3.903° and +2.393°. Use a larger measured span with clearance if possible, or reduce the path size. Neither end of the servo's full travel needs to be located.

Use samples.csv or create another copy with `python3 step13.py template my_samples.csv`. Each row is one observation. The CSV reader accepts multiple repeats and ignores unfilled template rows.

| Role | Measurement |
|---|---|
| anchor | Two different ticks bracketing zero, one at a negative physical angle and one positive. Use the median of repeats at each tick |
| zero | The tick that actually holds the drawing zero, including any measured residual error. Test again approaching from the other direction |
| check | Two or more independent interior ticks, at least one on each side of zero. Do not reuse an anchor or zero tick |

With just the anchors entered, run `python3 step13.py fit samples.csv`. It estimates the tick for zero by linear interpolation. Verify that width on the assembly, adjust in small steps if appropriate, then enter the actual observed angle and tick on the zero row. Keep only the finally verified tick as zero. An unverified estimate cannot be exported. Enter independent check readings as well. With the photo tool, you may download a partial CSV, run fit, then add more measurements in the same tab and download again.

### Optional attended manual jog

Use a dedicated PCA9685 with only these two actuators, a USB DualSense, Linux evdev and smbus2 or smbus. Verify positional holding and known safe starts on the correct devices before using this tool. Align the assembly to those starts. The first enabled command requests both starting widths immediately. Physically support both links against dropping when output ends. Disconnect actuator power before wiring changes.

Stop any other PWM programs. With actuator power isolated, verify the intended board, calibrated divider and initial FULL_OFF state. For setup with a previously verified divider see STEP12.md. The isolated preparation command changes board registers. Its syntax is `python3 step12.py --board 0x40 --bus 1 --prepare P --power-disconnected`. Replace P with the correct divider. Do not use an unknown reset value.

Replace P, NK, NA, LOW and HIGH with the verified divider, two actual starting ticks and a narrow approved tick window for the selected joint. Check wiring, bus, device path and leg label. The preview makes no writes.

```sh
python3 step13.py jog --leg RM --joint k --address 0x40 --channels 1 2 --prescale P --at NK NA --window LOW HIGH
```

After checking the preview and physical setup, append `--bus 1 --device /dev/input/event2 --supported --write-pwm` to the same jog command to enable the attended fixture. Hold the controller with both sticks neutral, release L1 and then hold it. Each deliberate left-stick tap to the right adds one tick. Left subtracts one tick. Recenter the stick after each tap. Wait for the mechanism to settle before recording. Tick direction can be reversed relative to angle direction. The other servo keeps its start tick. For the ankle repeat with joint a and that servo's own window. Return to a known start under control before the next test.

Release L1 or press Circle to terminate. The active jog times out at 90 seconds. A handled exit requests FULL_OFF on the dedicated board, which may release the load. A stalled process, bus failure or sudden Jetson shutdown may leave old pulses active. Keep the independent cutoff within reach. Only physical inspection can confirm actual stop behavior.

## 4. Generate the Step 12 calibration

Use observations.csv instead of samples.csv when using the photo export. Replace uppercase placeholders with real values. VK and VA are guarded position-command speed caps in degrees per second. AK and AA are guarded position-command acceleration caps in degrees per second squared. TOL is your allowed zero error, repeat spread and absolute check residual in degrees. These independent engineering choices cannot be identified from static measurements. Fit without --out works while they are unknown.

```sh
python3 step13.py fit samples.csv
python3 step13.py fit samples.csv --leg RM --address 0x40 --channels 1 2 --prescale P --speed VK VA --accel AK AA --tol TOL --out measured.csv
python3 step12.py --check --bench RM --cal measured.csv
```

The map preserves the three-point Step 12 format. For q on the side containing anchor (q_s,n_s), the tick is round(n0 + q(n_s − n0)/q_s). The fit reports both signed slopes. It accepts reversed servos, refuses extrapolation, and reports check errors in degrees by inverting the fitted mapping at each independent tick. Large disagreement between approaches may indicate backlash or load dependence. Revisit measurements or use a narrower tested span if the piecewise linear fit is inadequate. The previously measured full travel estimates do not substitute for this local calibration.

## 5. Validate the foot path

First use the exact measured map for offline preflight. The fixed hip has zero yaw. Refuse a path outside calibrated travel, above supplied sampled rate limits or near a planar singularity. Increase --travel to slow the path or reduce --up and --outward if needed. Do not increase limits merely to silence a fault.

```sh
python3 step13.py path --leg RM --cal measured.csv --up 5 --outward 5 --travel 2 --hold 3 --csv preview.csv --sheet readings.csv
```

The default path uses a nominal 50 Hz clock, two seconds per move and three seconds at each station. The online driver never sends catch-up frames, so wall time can be slightly longer. Use a longer hold or fixed video if needed. The check applies to sampled angle references before tick rounding. The preview also gives predicted positions after tick rounding. Actual servo tracking, deadband, load and backlash need measurement.

The following is the optional powered version for a supported test rig at the two verified drawing zeros. Check the device identifiers and use exactly the same motion settings that passed the preview. No other PWM sender should be active. Keep clear of the linkage.

```sh
python3 step13.py path --leg RM --cal measured.csv --up 5 --outward 5 --travel 2 --hold 3 --address 0x40 --bus 1 --device /dev/input/event2 --supported --write-pwm
```

The centered L1 sequence starts the precomputed path. Release L1 or press Circle to terminate. The driver stops after the last home hold. The terminal identifies each station. Capture positions after settling, before the outputs turn off. Record the observed tip coordinates relative to K at all five stops using an independent ruler or calibrated photo. Keep target columns unchanged. Use validation.csv only for the default distances, or generate your own sheet above.

```sh
python3 step13.py score readings.csv
```

This reports signed x and z error, Euclidean distance error, RMS distance over the five stations, largest error and maximum home return shift relative to the first observation. A common offset at every stop suggests checking K, marker placement and zero alignment. Reversed motion suggests a channel or sign error. Poor return repeatability suggests checking backlash, compliance, binding and measurement variation. Five held positions test static accuracy, not continuous path tracking.

### Files and reading

* step13.py contains the CLI, calibration13.py processes observations, path13.py handles geometry, and bench13.py connects to the Jetson. The earlier programs remain available. Use `python3 step12.py` for Step 12.
* [Lynch and Park, Modern Robotics](https://modernrobotics.northwestern.edu/nu-gm-book-resource/inverse-kinematics-of-open-chains/) Chapters 4 and 6 cover forward and inverse kinematics. Chapter 5 describes the point velocity and singularity concepts used here. [Sections 9.1–9.2](https://modernrobotics.northwestern.edu/nu-gm-book-resource/9-1-and-9-2-point-to-point-trajectories-part-2-of-2/) cover fifth-order time scaling.
* [NXP PCA9685 data sheet](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf) §§7.3.1–7.3.5 describe the driver register settings. [Adafruit servo calibration guidance](https://learn.adafruit.com/adafruit-16-channel-pwm-slash-servo-shield?view=all) explains individual calibration and mechanical limits.
