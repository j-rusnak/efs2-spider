# Spider Robot · Automatic relay power

> Run commands from [`step13/`](../step13/). See the [current setup](../README.md) for walking and shutdown.

Both relay helpers are in the `step13` directory. See [Step 15](CLEARANCE15.md) for the clearance checks and the [project guide](../README.md) for current controls.

## Hardware assignments

The two high-trigger relay modules use physical header numbers in Jetson.GPIO BOARD mode. The two normally open contacts switch the positive 6 V supply. The servo ground return stays connected. Confirm that the input interfaces are safe for 3.3 V logic and stay inactive during startup and after GPIO release. Never apply 5 V or 6 V to a Jetson signal pin.

| Header pin | PCA9685 | Powered group | Channels in LF, RF, LM, RM, LR, RR order |
|---|---|---|---|
| 24 | 0x40 | Six knees | 1, 2, 3, 4, 5, 6 |
| 11 | 0x41 | Six ankles and six hips | Ankles 1 through 6, hips 7 through 12 |

Powering one board supplies every servo connected to its V+. A program sending a pulse to one channel can still cause movement elsewhere at power-up. Support the body and limbs independently, keep hands clear and keep a physical power cutoff within reach. Verify that the buck converter, relay contacts, fuse, wires and connectors can carry the actual connected loads and inrush. The software cannot test these ratings.

## Check for a connection between the two V+ outputs

1. With all power sources removed, verify zero voltage and let the capacitors discharge. Only then use resistance mode to recheck V+ on one board to V+ on the other. If the settled reading is near the resistance of the meter leads, stop. Trace the V+ link between boards and the two NO outputs before powering either relay. Shared grounds are expected. An unintended V+ link can let one relay feed all 18 servos.
2. With power off, secure insulated meter leads for **DC volts** across V+ and GND on the board you will observe. Use the voltage jack. Attach leads before energizing and power the system off before moving leads. If you cannot reach the test points safely, have a teammate expose them.
3. Power the Jetson. Run `python3 center14.py relays` to show the pinout and `python3 center14.py check` to read both boards. If they are asleep or unprepared, run `python3 center14.py prepare --relays-off`. It holds both signals LOW and asks you to confirm both servo rails measure 0 V before writing the boards. Keep the original `--power-disconnected` option for a physically isolated servo supply only. If a board reports active PWM or an unknown configuration, keep servo power off and inspect the board. Never override a failed check.
4. Only with the two V+ paths separate and an accessible physical cutoff, make the checks below. The relay tester checks all 32 PWM channels are FULL_OFF before the timed HIGH command. It sends no servo pulses. Follow its two confirmations. Each command lasts up to five seconds. Enter or Ctrl+C requests an early stop. The `--other` option changes the measurement instructions, not the relay being tested.

| Command | Meter on 0x40 | Meter on 0x41 |
|---|---|---|
| Neither relay requested | 0 V | 0 V |
| `python3 relay_pair14.py --live 24 --other` | About 6 V | **0 V** |
| `python3 relay_pair14.py --live 11 --other` | **0 V** | About 6 V |
| After either test | 0 V | 0 V |

With one meter, check the bold column during each opposite-board test. Use the same command without `--other` to verify a selected output if needed. Check both rails have dropped to 0 V after the test. If the wrong board powers up, both boards power up from one relay, a relay sticks, or a servo moves unexpectedly, cut power and inspect the wiring. A click alone cannot establish the voltage. Recheck board readiness after each power cycle.

## First motion and centering

1. Keep the assembly securely supported. Confirm the selected joint has clearance for the initial movement. A tester center of 1500 µs does not guarantee a specific tick count on these boards. No servo has position feedback here.
2. Run `python3 zero14.py RM.k --practice` to rehearse over Bluetooth. Then, if the starting position is safe, run `python3 zero14.py RM.k --live`. Review the displayed starting count. It uses that joint’s saved zero if present, otherwise the nominal estimate of 307. A previously verified starting count can be specified with `--at N`. Confirm only the exact token shown on the terminal.
3. Release all controls and wait for READY. Hold L1 alone and keep both sticks centered until the Holding message. Only physical pin 24 is requested HIGH for this knee. Verify the correct joint responds. The right-middle knee is 0x40 channel 4. For RM.a the relay is physical 11 and the output is 0x41 channel 4. For RM.h it is physical 11 and 0x41 channel 10.
4. After a half second, tap the left stick right or left for one tick at a time. Recenter between taps. Keyboard + or - then Enter also works with L1 held, subject to the Bluetooth activity check. The 280–335 software bounds do not define mechanical travel. Stop at any sign of binding. There is no special 311 limit.
5. Release L1 to end. Both pins are commanded LOW and the boards are checked FULL_OFF before the save prompt. Save only if the drawing zero was actually observed. Circle, R1, Ctrl+C or q then Enter cancels. If PAD ACTIVITY MODE appears, tap X once per second as prompted. A disconnect, stale report, timing fault or bus error ends the run. There is no automatic restart.

## Sequence check

Use `python3 sequence14.py --live RM.k` for a one-second test at **307 ticks** only when that count is safe. This diagnostic always uses 307 and does not read saved zeros as targets. `python3 sequence14.py --live RM.a` checks the other board. A subset such as `python3 sequence14.py --live RM.k RM.a` switches the two supplies on in stages and uses one PWM output at a time. The no-joint form tests all 18 only after all starts are safe. Hold L1 throughout. Release, Circle, R1, Enter or Ctrl+C ends the test.

Relays stay engaged through the 1.5 second PWM gaps. The line `32/32 FULL_OFF` after a joint reports the PWM registers after its pulse has ended. Some servos can keep holding while V+ is present. The full pass can draw more current than a one-joint test. Do not run it until verified for that load.

## Other programs

- `center14.py free` and `trim` retain their original wired, attended checks and now use the appropriate relay. Free is for a disengaged horn only.
- Step 12 monitor and Step 13 jog/path hardware output retain the explicit USB, support, calibration or verified-start, and `--write-pwm` requirements. They now require the physical Step 14 channel assignments on bus 1 at prescale 121. For Step 13 fit/jog the RM wiring arguments are `--leg RM --address 0x40 --ankle-address 0x41 --channels 4 4`. Paths use the addresses in the calibration CSV. A legacy two-channel, one-board file is refused. Do not reuse old measurements for a different board.
- The wireless gait and IMU programs remain previews. No walking command is enabled by this update. Earlier standalone bench scripts such as test_legs.py do not use these interlocks. Keep them stopped.
- The main loop polls the controller during the 100 ms settling delay after each relay command. An additional software watchdog requests both pins LOW after 250 ms without a validated control-loop update, checked about every 20 ms. It cannot guarantee shutdown if the process or kernel freezes, a GPIO floats, or a contact welds. The hardware cutoff is independent of the Jetson.

## References

- [NVIDIA Jetson.GPIO application guide](https://github.com/NVIDIA/jetson-gpio) covers BOARD numbering and GPIO setup and cleanup.
- [NXP PCA9685 datasheet](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf) explains LEDn_OFF_H and ALL_LED_OFF_H.
- [OMRON relay safety precautions](https://www.ia.omron.com/product/cautions/36/safety_precautions.html) cover load type, inrush and contact life.
- [Fluke meter guide](https://assets.fluke.com/manuals/78______umeng0100.pdf) covers de-energized resistance measurements.
