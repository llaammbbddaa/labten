# ECE 3301 Lab 10 bench guide

Use this guide with the firmware already in `ten.X`. Start in **Part A with motor VM and servo power physically disconnected**. In Part B, scope the actuator signals and measure the encoder before asking the instructor to sign off on motor power. Part C uses the motor curve you measure in Part B.

Print Appendix B of the handout and fill in its **Expected** column before the session. Enter measured values, pass/fail results, CSV filenames and scope capture names as you run each test. The full grading script is in §10.3. [Capstone handout](ECE3301_Lab10_Capstone.pdf)

## 1. Prepare the one-page pre-lab

Bring these eight items to motor-power sign-off. Use your actual module markings and motor label.

1. Draw the pin map using the signal names printed on each module. Include power rails and grounds.
2. Show the PWM calculation. At 16 MHz with Timer2 prescale 1 and PR2 = 199, the period is 50 µs and one period has 800 duty counts. At 25%, 50% and 75%, the counts are 200, 400 and 600. The corresponding `(CCPR1L, DC1B)` values are `(50,0)`, `(100,0)` and `(150,0)`.
3. Show the Timer3 reloads. At 1 µs/count, the reload is `65536 − interval_us`. For 1000, 1500 and 2000 µs pulses, the high-interval reloads are 64536, 64036 and 63536. The matching low-interval reloads are 46536, 47036 and 47536.
4. Record rated motor voltage, gearbox ratio and rising-A pulses per motor revolution. Predicted output-shaft CPR is pulses per motor revolution × gear ratio. A single edge in a 200 ms window resolves `300 / CPR` RPM.
5. Choose VM and the duty cap for the motor label. The handout gives 12 V at 12 V VM with a 100% cap, or 6 V at 9 V VM with a 66% cap. Apply any lower instructor limit. Record VM, cap, supply current limit and the module’s current-limit resistor.
6. Show the UART calculation. With BRG16 and BRGH enabled and divisor register 34, `16,000,000 / (4 × 35) ≈ 114,286` baud, about −0.79% from 115200.
7. Draw DISARMED, ARMED and FAULT. Label the ARM guards, each of the seven faults, the immediate E-STOP cut and the ACK recovery conditions in sections 4 and 6 below.
8. Estimate about 2.1 ms per 16-character LCD row at 16 MHz. Compare that estimate with your RE2 trace in Part A and explain why each dispatch writes one row.

## 2. Wire the station with supplies off

Set the Curiosity HPC VDD jumper to 3.3 V. Measure the logic and LCD rails before inserting modules. Clamp the gearmotor, leave the shaft and servo horn unloaded, and keep the bench output switch within reach. Power down before changing wiring. Leave both mikroBUS sockets empty.

| Connection | Wiring and check |
|---|---|
| Power | Board 3.3 V supplies logic. Board 5 V supplies the LCD. Bench CH2 at 5.0 V supplies only the servo. Bench CH1 supplies driver VM directly. Join grounds at the driver and return motor and servo currents directly to their supplies. |
| Pots and buttons | RA0/AN0 is onboard POT1 throttle. Connect a separate 10 kΩ pot across 3.3 V and ground, with wiper to RA1/AN1 for battery. RB0 ARM, RB1 E-STOP, RB2 MODE and RB3 ACK each have a 10 kΩ pull-up to 3.3 V and a switch to ground. |
| Indicators | RA2 red FAULT, RA3 yellow LOW and RE1 green ARMED each use a 330 Ω series resistor. RA4 marks safety execution, RA5 toggles every 500 ms, RA6 indicates RPM mode, RA7 indicates a current host link. RE0 drives the buzzer. Verify its polarity and set `BUZZER_ACTIVE_HIGH` accordingly. RE2 is the second scope marker. |
| LIS3DH | 3.3 V and ground, 0.1 µF bypass. RC3 → SCK, RC5 → sensor SDI, sensor SDO → RC4, RB5 → CS with a 10 kΩ pull-up. Expected ID is 0x33. Leave onboard S2 alone. |
| BMP280 | 3.3 V and ground, RD0 → SCL, RD1 → SDA, both pulled up to 3.3 V. CSB high, SDO low selects the default `BMP_ADDRESS=0x76`. If SDO is strapped high, set 0x77. Expected ID is 0x58. |
| LCD | VSS and R/W to ground, VDD to board 5 V, V0 to the contrast-pot wiper. RS → RD2, EN → RD3, LCD D4–D7 → RD4–RD7. Backlight anode to 5 V through 100 Ω, cathode to ground. |
| USB–TTL | Use 3.3 V logic. RC6/TX → adapter RX, adapter TX → RC7/RX, common ground. Leave adapter VCC disconnected. |
| Driver | RC2/CCP1 → DRV8871 IN1, 10 kΩ from IN1 to ground, IN2 tied to ground. Connect OUT1/OUT2 directly to the motor leads. Fit a 100 µF capacitor rated at least 25 V across VM/GND at the module, observing polarity. Start CH1 current limit at 1.0 A unless the instructor specifies otherwise. Leave VM disconnected. |
| Encoder and servo | Encoder A → RC1/CCP2, B → RB4. Use 3.3 V encoder power if rated for it. If it requires 5 V, check level translation with the instructor before connecting A/B to the PIC. Leave onboard S1 alone. Servo orange → RC0, brown → common ground, red → separate CH2 only after the pulse test. |

**Programmer check:** RB5 is the accelerometer chip select, so this image sets LVP off. Select the lab’s high-voltage-entry ICSP programmer in MPLAB X and leave RB6, RB7 and MCLR available. If the station has only the onboard programmer, obtain the instructor’s alternate pin assignment before flashing.

## 3. Build, program and start a log

1. Open the `ten.X` project in MPLAB X. Confirm **PIC18F46K22**, **XC8 3.10**, and `_XTAL_FREQ=16000000` in the build command for `LCD.c`. Stage and calibration values are in [bench.h](bench.h).
2. For the first run, keep `LAB_STAGE=1`. Choose **Clean and Build Main Project**, then **Make and Program Device Main Project** using the selected programmer. Repeat after each stage or calibration change. From the project directory, `make clean && make` performs the build.
3. Connect the USB–TTL adapter. From the project directory run the commands below. Substitute the port reported by your computer. On Windows, for example, use `python host.py COM5 part_a.csv`.

   ```sh
   python3 -m pip install pyserial
   python3 -m serial.tools.list_ports
   python3 host.py /dev/ttyUSB0 part_a.csv
   ```

4. With the logger open, press MCLR. Expect `#RESET,MCLR`, the CSV header and about ten data rows per second. The logger sends H every 250 ms. Use a **new filename for each run** because the logger opens its output file for writing. Keep it running through reset tests. [Host logger](host.py)

| Type a key, then Enter | Action |
|---|---|
| `p` / `r` | Pause / resume host heartbeat |
| `x` | Latch remote stop |
| `z` | Start a fresh pressure baseline while DISARMED |
| `?` | Print state, fault mask, mode, task timing and encoder edge total/direction |
| `w` | Deliberately hang the foreground for the Part C watchdog test |
| `q` | Close this log |

## 4. Part A — prove the interlocks with actuator power disconnected

1. **Establish a healthy idle.** Set throttle to 0%, battery above 40%, and release all buttons. Rest the board on the bench. With heartbeats arriving and valid IMU and pressure readings, allow 20 valid pressure samples at 100 ms intervals for the baseline. Look for state `D`, fault mask `00`, link OK and baseline `READY`. A short MODE press and release cycles Status, Motor, Baro and IMU. Unavailable fields show `----` on the LCD or `---` in the CSV.
2. **Check scheduler timing.** Probe RA4 for a nominal 5 ms start-to-start period. Its high width is safety-task time. Probe RE2 for one LCD row write. To inspect the 1 ms Timer0 tick, set `SCOPE_TICK=1`, rebuild and flash, then restore it to 0 and reflash for LCD timing. Use the board and scope for acceptance.
3. **Exercise the inputs (D3–D4).** Sweep one pot while holding the other fixed. LOW enters at ≤35% and clears above 40%. Three consecutive 10 ms readings at ≤20% latch CRITICAL. Raise battery above 25% before ACK. Rotate the board 90° about two axes and watch roughly 1000 mg of gravity move between axes with the expected sign. While DISARMED, type `z`, wait for `READY`, lower the board to the floor and return. Altitude should go negative and return near zero. For F7, record 60 s at rest after the baseline is ready.
4. **Prove a normal arm and cut.** ARM requires a stable release and a fresh press, throttle <5%, a heartbeat within 1 s, valid analog inputs, healthy battery, fresh IMU and barometer, baseline ready, E-STOP released and an empty fault latch. Press ARM at idle. Look for `A` and green RE1. Raise throttle above 5% and scope RC2 high. Trigger on RB1 falling and press E-STOP. RC2 must fall and stay low across later safety passes. Save this sign-off trace. A fresh ARM press during normal ARMED operation disarms.
5. **Prove unsafe starts are refused (D5–D6).** Cold-boot with ARM held and throttle at maximum. Capture `#RESET,POR` and IN1 staying low. Release ARM, return to idle, wait for the guards, then press ARM afresh. Separately attempt ARM with throttle at 20%, battery critical, heartbeat paused for over 1 s, and IMU absent. Restore healthy conditions between attempts. Capture the specific `#ARM_REFUSED` reason and verify two chirps each time.

**Recovering from a fault:** Correct every active cause, return throttle below 5%, release ARM and E-STOP, then press ACK afresh. Look for `D` and mask `00`. A held ACK cannot recover later. A separate new ARM press is required to run again.

## 5. Part B — measure the signals, then characterize the motor

Follow this order. Keep VM disconnected through steps 1–4.

1. Set `LAB_STAGE=2` and enter the approved `DUTY_CAP_X10` in tenths of a percent. The shipped value is zero. For example, enter 660 for an approved 66% cap. Clean, build and flash. Select DUTY mode. With all guards healthy, arm at idle.
2. **PWM (D7/F1).** Probe IN1 to ground. Adjust throttle using the logged **applied** `duty_x10` as your reference. Throttle scales to the cap, so 50% throttle need not produce 50% duty. Measure attainable points up to the cap. At 0% expect steady low. At 25%, 50% and 75% expect high times of 12.5, 25 and 37.5 µs. Full duty is steady high if permitted. At intermediate duty check 20 kHz ±2% and high time within ±1 µs. Capture frequency and positive width on screen for F1. If capped below 75%, capture the highest permitted point and label it with the actual duty and cap.
3. **Servo (D8/F2).** With the servo unplugged, probe RC0 at armed throttle 0/50/100%. Check nominal 1000/1500/2000 µs pulses and a 20 ms frame. Disarm, switch supplies off, connect the unloaded servo to CH2 at 5.0 V, then find the endpoints where it travels freely. Enter those widths in `SERVO_MIN_US` and `SERVO_MAX_US`, rebuild and reflash. Verify the clamped widths within ±10 µs, frame within ±1%, neutral at 1500 µs and jitter ≤20 µs peak-to-peak with scope persistence under full activity.
4. **Encoder (D9).** While DISARMED, scope A and B while hand-turning the shaft. Confirm 0–3.3 V signals and approximately 90° phase separation. Type `?`, record `#ENC,edges`, turn the **output shaft exactly ten turns** one way and record the count again. Compute `delta = (end − start) modulo 65536`. Enter **delta** in `EDGES_IN_TEN_TURNS`; measured CPR is `delta / 10`. Record the B level for the forward direction and compare CPR with the label prediction (±2%, or explain). Rebuild and flash so logged RPM uses this measurement.
5. **Obtain instructor sign-off before connecting VM.** Show the pre-lab, Part A interlock/E-STOP traces, unpowered PWM results, servo measurements and hand-turn CPR. With supplies off, connect the approved VM. Recheck the clamp, capacitor, current limit and common ground. Start at idle and increase duty gradually.
6. **Measure the open-loop baseline (F5).** Start a new log such as `baseline.csv`. In DUTY mode find the lowest applied duty at which the unloaded motor reliably starts from rest. At the lowest steady speed, scope A and record the longest rising-edge interval. Enter the start duty in `START_DUTY_X10` and the interval in `MAX_EDGE_SPACING_MS` (round up to whole ms). The firmware applies the ×3 margin and a default 300 ms startup grace. Rebuild and flash before testing encoder loss. Zero values leave this check inactive during commissioning.
7. Hold **at least five distinct applied duties** from reliable start through cap for ≥3 s each. Average the steady portion at each duty. Record paired `rpm` and `duty_x10`, VM and cap. At three duties compare logged RPM with `60 × frequency_A_Hz / measured_CPR`; target agreement is ±3%. These pairs supply the Part C table.

## 6. Part C — tune RPM control and run the final demonstration

Set `LAB_STAGE=3`. In `MOTOR_CURVE`, retain the initial `{0u, 0u}` and append at least five measured **{shaft RPM, applied duty in tenths of a percent}** pairs. Both columns must increase and stay within the approved cap. The final RPM is the maximum target. Confirm CPR, start duty and edge spacing are populated. [Station settings](bench.h)

1. **Feedforward run (D14/F6).** Set `KP_X1000=0`, rebuild and flash. Start `steps_kp0.csv`. While DISARMED, hold MODE for at least 1 s, then release. Confirm RA6 lights and the CSV says `RPM`. Arm at idle. Choose two targets inside the measured steady-speed range. Use `rpm_tgt` to set each one, hold each for ≥5 s, then return to idle for ≥5 s.
2. **Tuned run.** Increase gain in small steps and repeat the same sequence. `KP_X1000` is 1000 times the gain in percent duty per RPM. Save the final gain and log, e.g. `steps_final.csv`. For each step record rise time, peak overshoot and signed steady error `target − measured`. From neighboring baseline points find `m = ΔRPM / Δduty_percent`. For unsaturated operation compare measured error with `e0 / (1 + m × Kp)`, where `e0` comes from the zero-gain run.
3. **Final demo.** Use the final calibrated build and open `final_demo.csv` before pressing MCLR. Run the handout’s D1–D17 script with the TA. Keep the logger open throughout. Repeat D1–D9 from the earlier stages under their specified power conditions. For D1 show 3.3 V ±0.1 V on the meter. For D2 show reset, header, 10 Hz rows and all four LCD pages.

| Demo | What to do and save |
|---|---|
| D10 / F3 | Under full activity at 50% applied duty if permitted, trigger CH1 on RB1 falling and probe IN1 on CH2. Cursor from the button edge to **final** IN1 low. Require ≤1 ms, latched shutdown and neutral servo next frame. |
| D11 / F4 | Trigger CH1 on the AN1 wiper falling through 0.66 V at 3.3 V VDD. CH2 stays on IN1. Sweep into CRITICAL and measure to final IN1 low. Require ≤50 ms. |
| D12 | Exercise E-STOP (mask 01), remote `x` (02), heartbeat loss while ARMED (08) and encoder loss (40) separately. Release E-STOP, consume the one-shot stop, resume heartbeats or restore encoder A as appropriate. For encoder recovery, turn the unloaded shaft with drive off to produce a new A edge. At idle show ACK while ARM is held is ignored, then release both and press ACK afresh. Verify DISARMED before the next ARM press. |
| D13 | Use the designated logic jumper for fault injection. Open BMP280 SDA for 2 s. Expect mask 20 after the 500 ms freshness limit and continued RA4 pulses. Restore SDA, wait for fresh pressure and recover. During steady drive above reliable-start duty, open encoder A on the logic side. Measure bit 6 latency against the three-spacing window. Repeat in both modes. Keep the shaft free. |
| D14 | Present both step runs, the two measured responses and the error predictions. |
| D15 | With the logger open, type `w`. Capture `#RESET,WDT`, IN1 low and a held ARM failing to restart motion. Repeat MCLR and cold POR to verify reset identification. |
| D16 / F8 | Run the motor, move the servo, and keep UART, LCD and both sensors active. Capture RA4 period and width. Type `?` for `#TIMING` task maxima in µs. Check every numeric row for `gap_us ≤ 15000` and `drops = 0`. Use scope measurements on the board for timing acceptance. |
| D17 | Be ready to explain the duty/RPM curve, drive/coast operation, which edges CPR counts, how the guarded PWM commit prevents re-enabling after E-STOP, and why only a completed safety pass services the watchdog. |

Fault masks are hexadecimal and combine when several causes latch. Additional single-cause masks are 04 for critical battery, 10 for IMU ID/staleness and 20 for stale barometer. If ACK is refused, inspect `?`, restore each cause and release the buttons before trying again.

## 7. Turn the measurements into the submission

- **Read the logs.** The outer CSV columns are `pc_s` and `pic_line`. Import with a CSV reader first, then split `pic_line` on commas. Numeric telemetry has 18 fields. Keep reset and diagnostic lines as events. Use PIC `t_ms` for step timing within one boot and `pc_s` across resets. Convert `duty_x10 / 10` to percent. Missing values appear as `---`.
- **Prepare F1–F8.** Export the scope PNGs for F1 PWM, F2 servo persistence, F3 E-STOP latency, F4 battery latency and F8 safety timing. Show units, measurement readouts and relevant cursors. Plot F5 RPM versus applied duty with reliable start marked. For F6 plot target, measured RPM and applied duty against time for both gains. For F7 select 60 s of stationary `#ALT,t_ms,raw_cm,filtered_cm` data after calibration. Plot both traces and report both standard deviations in cm. Use the CSV data for the plots.
- **Write the report.** Use 11-point type and at most 12 pages excluding appendices. Include the ≤150-word abstract, system and power diagrams, final pin map, schematic and hardware specs, timer/ISR ownership, task periods and measured worst runtimes, state diagram and duty commit rule. Add the completed acceptance matrix, numbered and captioned F1–F8, anomalies and conclusion. Answer all six §13.2 questions with your data, including RPM resolution, braking vs coasting, timing, P-control error and watchdog restart behavior. Append key source listings and a CSV excerpt.
- **Package the final calibrated project.** Clean and build the final Part C configuration, explain remaining build warnings, then clean the project. Create `Lab10_<LastName(s)>.zip` containing the project without `build/` or `dist/`, the report PDF, open-loop baseline CSV, both RPM step-response CSVs, the full final-demo CSV and the named scope PNGs. Include the altitude log if recorded separately. Open the archive and check the files before uploading to the course site. [Submission and report requirements, §§12–13](ECE3301_Lab10_Capstone.pdf)
