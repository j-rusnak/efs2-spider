# Spider Robot

An 18-servo hexapod driven by an NVIDIA Jetson Nano and a Bluetooth DualSense controller. Each leg has a hip, knee and ankle. The controller plans foot trajectories for wave, ripple and tripod gaits, solves the joint angles, and sends position commands to two PCA9685 boards.

**Current walking program — [Step 20 v5](step13/walk20.py).** In BODY mode, stick up follows the nose. In PAD mode, stick up follows the direction the controller’s USB-C edge points across the floor. Both modes use the right stick for turning.

## CAD and build photos

The [CAD directory](cad/) contains 12 binary STL meshes. The filenames retain the original print counts and revision labels. Browse the [build photos](docs/photos/) for assembly context. The photos are in HEIC format.

| Assembly | Parts | Quantity guidance |
| --- | --- | --- |
| [Legs](cad/legs/) | Coxa, femur, tibia, servo cradle and feet | Six of each leg segment and 12 cradles. Check the contents of `robotfeet.stl` before duplicating it. |
| [Chassis](cad/chassis/) | Jetson bottom plate, buck tray, tray bar and two head files | The plate and tray are marked 1×. Compare the head files for cable routing before printing. The bar has no count label. |
| [D455 mount](cad/camera/) | Camera cradle and pan base | One of each. |

STL files do not specify units. Check the scale against a known mounting dimension in your slicer before printing. For motion clearance, see the [leg clearance guide](docs/CLEARANCE15.md). The software checks a simplified model and does not test collisions between these meshes.

## Try it without a robot

From the repository root on Linux or WSL, run the following commands with Python 3.11 or later. The offline examples and test suite use the standard library.

```sh
python3 step13/step9.py --gait all --estimates
python3 step13/clearance15.py --gait wave --move arc-left
python3 tests/run.py
```

The first command compares gait timing and foot support. The second checks modeled leg clearance through a left turn. The tests stage Python sources in a temporary directory, use simulated devices and exercise controller input, kinematics, relay shutdown, IMU failures and recovery. Measurements from the real robot stay out of the simulation.

## Run on the Jetson

Keep the [step13](step13/) directory together. It contains the current walker and its dependencies. The name matches the Jetson installation at `~/spider_robot/step13`, the offline test runner and the Git rules for local calibration files. The scripts import neighboring modules and look for calibration files beside them.

1. Preserve the existing Jetson installation and back up its local JSON files privately. Use a separate checkout for testing.
2. Read [Hardware and calibration](docs/HARDWARE.md) before using a controller or powering a servo. Restore only the profiles measured for this assembly.
3. With the servo supply off, change into `step13` and check the saved centers, then try the controller and practice modes.

```sh
cd step13
python3 calibrate16.py
python3 walk20.py --pad-check
python3 walk20.py --practice
```

Use R1 to exit each controller test. The pad check requires a paired, mapped DualSense. The walking preview and practice mode also need this robot’s center and travel records. A fresh checkout can run the offline examples above without those records.

> **Powered operation** — `--live` can start standing automatically when the controls are centered. Support the chassis against a fall, keep limbs clear and have an independent power cutoff within reach. The servos have no position feedback to this program. A power cut can drop the robot.

See [Walking and stopping](docs/HARDWARE.md#walking-and-stopping) for powered modes and fault handling.

## Controls

| Input | Step 20 behavior |
| --- | --- |
| Left stick | Translate. More deflection requests longer, faster steps. |
| Right stick, horizontal | Turn the body. |
| L1 | Toggle BODY and PAD after touchdown and neutral input. |
| Circle | Cycle wave → ripple → tripod. |
| X | Raise the requested maximum speed by 5% per tap for this session. |
| Center both sticks | Land and hold the current stance in continuous mode. |
| `zero` + Enter | Realign the two headings while stationary with both devices pointing the same way. |
| `sit` + Enter | Return to the home stance and descend using a matching saved sitting record. |
| R1 or `q` + Enter | Request immediate servo power shutdown. |

### If heading tracking fails

After standing starts, an isolated IMU fault ends the current swing and switches to BODY only. Center the sticks until `READY`, then give a fresh command. Heading and tilt checks stay off for the rest of the run. Restart with both sensors working to restore PAD. A pre-existing chassis tilt hold stays latched. Bluetooth loss, invalid controller reports, relay faults and PWM errors still stop operation.

## Code map

| Area | Start here |
| --- | --- |
| Geometry and joint limits | [Hip-frame math](step13/spider_math_hip.py) · [Leg frames](step13/leg_frames.py) · [Workspace](docs/STEP6.md) |
| Motions and loads | [Jacobian](docs/STEP7.md) · [Statics](docs/STEP75.md) · [Foot swing](docs/STEP8.md) · [Gaits](docs/STEP9.md) |
| Body motion and sensing | [Planar drive](docs/STEP10_PLANAR.md) · [Six-DOF motion](docs/STEP10_6D.md) · [Attitude estimation](docs/STEP11.md) |
| I/O and calibration | [Control loop](docs/STEP12.md) · [Leg calibration](docs/STEP13.md) · [Photo measurement tool](step13/measure.html) |
| Assembled robot | [Relays](docs/RELAYS14.md) · [Clearance](docs/CLEARANCE15.md) · [Centers](step13/calibrate16.py) · [Sitting](step13/sit17.py) · [Walking](step13/walk20.py) |
| Earlier walkers | [Step 18](step13/walk18.py) · [Step 19](step13/walk19.py) |
| Reproducible checks | [Examples](step13/examples/) · [Offline tests](tests/) |
| Separate utilities | [Jetson networking](tools/network/) · [Original single-leg bench tools](legacy/single_leg/) |

The numbered guides document the build as it evolved. Earlier fixture wiring and controls can differ from those on the assembled robot. The historical files in `tests/reference/` provide offline regression comparisons only.

## License

[MIT License](LICENSE) © 2026 Joseph Rusnak.
