# Hardware and calibration

[Back to the project](../README.md)

The assembled robot runs the Python files in `step13/` together on a Jetson Nano. The runtime targets Python 3.6 or newer on Linux. The full desktop test runner uses Python 3.11 or newer. Run the commands below from `step13/`.

## Hardware interfaces

| Device | Connection | Function |
| --- | --- | --- |
| PCA9685 at `0x40` | I²C bus 1, relay on physical BOARD 24 | Knees on channels 1–6 |
| PCA9685 at `0x41` | I²C bus 1, relay on physical BOARD 11 | Ankles on channels 1–6 and hips on 7–12 |
| Chassis IMU | I²C bus 1, default `0x68` | Gyro and acceleration samples for relative heading and tilt |
| Sony DualSense | Bluetooth, Linux event and hidraw devices | Sticks, buttons, motion and link freshness |

Each six-channel group uses LF, RF, LM, RM, LR, RR order. Pin numbers refer to the physical header. Check the assembly against [the relay wiring guide](RELAYS14.md) and the mapping in [center14.py](../step13/center14.py). The IMU identity register and its I²C address serve different purposes.

The hardware path uses `evdev`, `smbus2` or the system `smbus` module, and `Jetson.GPIO` for powered operation. Bluetooth setup uses the host’s BlueZ utilities. The Jetson account needs access to the matching input, hidraw, I²C and GPIO devices. Run only one actuator program at a time.

## Preserve this robot’s measurements

Keep a private backup of the original `step13/` directory before changing installations. The following files are local to the hardware and ignored by Git. Copy existing records together for the same robot and controller. Leave the original files intact until the new checkout has passed its offline and practice checks.

| File in `step13/` | Purpose |
| --- | --- |
| `pinout14.json` | Board mapping and 18 individual center counts, required by the walker. |
| `travel17.json` | Measured knee and ankle references tied to the saved centers. |
| `hip18.json` | Hip direction and scale, required for powered walking. |
| `ps5_map13_bt.json` | Verified Bluetooth controller mapping. The USB mapping, if used, is `ps5_map13.json`. |
| `imu_level13.json` | Chassis IMU profile for heading-enabled operation. |
| `sitting17.json` | Optional measured sitting path and drop. The `sit` command checks for a matching record. |
| `clearance15.json` | Optional assembly-specific clearance parameters. The default model uses unverified estimates. |

A change to servo centers can invalidate travel, hip or sitting measurements. The software checks several of these relationships. Never substitute simulated values or rename the example clearance file to claim a measured configuration. Keep the tracked CSV templates blank and save observations under new names.

### If records are missing

Use the stages below to identify the relevant tool. Review each program’s help and the physical setup before starting a measurement. Some teaching modes move the robot.

1. Check the wiring and separate relay feeds using [Step 14](RELAYS14.md). Review modeled gaps in [Step 15](CLEARANCE15.md).
2. With servo power disconnected, pair the DualSense and use `python3 wireless13.py --map`, then `python3 wireless13.py --check`. The Bluetooth and USB profiles are separate.
3. For a new IMU level reference, follow [imu_calibrate13.py](../step13/imu_calibrate13.py) on the supported plate. This reference is separate from the stationary gyro bias measured at each launch.
4. Run `python3 calibrate16.py` to inspect the saved centers. Use [Step 16](../step13/calibrate16.py) for individual center calibration and [Step 17](../step13/sit17.py) for measured travel, clearance and the optional sitting record.
5. Review `python3 walk20.py --help` for the hip measurement procedure. The powered hip check moves the right middle hip and requires a supported chassis with the leg unloaded.

## Walking and stopping

For normal operation, point the controller’s USB-C edge in the same direction as the robot’s nose as viewed from above. Hold both still during bias calibration. Small differences in tilt are allowed. PAD uses the difference between the two gyro-derived headings. The heading can drift over time.

| Command | Behavior |
| --- | --- |
| `python3 walk20.py --help` | Show the command options without opening devices. |
| `python3 walk20.py` | Preview the gait and directions using the local calibration. |
| `python3 walk20.py --pad-check` | Inspect controller motion and L1 without robot hardware. |
| `python3 walk20.py --practice` | Real controller and IMU input with simulated posture, no relays or PWM. |
| `python3 walk20.py --practice --body-only` | Rehearse with the Bluetooth controller and no IMU processing. |
| `python3 walk20.py --live --once` | Powered stand, then one gait cycle per deliberate stick excursion. |
| `python3 walk20.py --live` | Powered stand and continuous walking. |
| `python3 walk20.py --live --body-only` | Powered walking with both heading and tilt checks disabled from startup. |

**Before any powered mode**, start in the tested sitting position with hips aligned, use a clear level surface and support the chassis against a drop. Keep an independent physical cutoff accessible. Standing can begin as soon as startup checks pass and the sticks are neutral. Wait for `READY` before moving the sticks.

For a normal stop, center the drive controls and wait for all feet to land. Use `sit` only on the tested surface with space for the legs to spread and a valid saved descent. R1, `q` followed by Enter, and Ctrl+C request shutdown. Verify the rails are off before handling the robot.

During walking the program rejects IMU gaps above 40 ms and reports clipped robot axes. After an isolated heading failure it finishes the current swing and requires centered controls for at least 150 ms after touchdown. A new command then drives relative to the nose. An existing severe chassis tilt hold cannot clear on a sensor failure. Startup errors before standing can still abort setup.

## Optional tools

The [network tools](../tools/network/) are independent of walking. `spider_wifi.py` creates or reuses the SpiderRobot access point and prints its local password. Keep terminal output private. The DHCP check accepts `--client-mac` followed by the client’s Wi-Fi MAC address. Its help is available without opening a network socket.

The [single-leg programs](../legacy/single_leg/) assume a dedicated bench board. They can reset the entire PCA9685. Keep them separate from the assembled robot’s servo system.
