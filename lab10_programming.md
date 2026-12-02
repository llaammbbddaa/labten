# ECE 3301 Lab 10 programming guide

Build the PIC18F46K22 controller in three working stages. In Part A, prove the scheduler, sensors and safety supervisor with **motor VM and servo power physically disconnected**. In Part B, use the same supervisor to drive and measure the actuators. In Part C, use your measured motor curve to program RPM control and verify recovery under load. The implementation sequence below follows §§6–10 of the [capstone handout](ECE3301_Lab10_Capstone.pdf) and uses the register-level techniques from the [Lab 8 and 9 notes](lab8lab9.md).

## 1. Set up ten.X and establish safe reset behavior

1. Open this project in MPLAB X. The default configuration targets the PIC18F46K22 with XC8 3.10. It already lists the course LCD source and headers. Create a C source file under **Source Files** for `main.c`. Include `<xc.h>`, `<stdint.h>`, `<stdbool.h>` and the project’s `config.h` there. Include configuration pragmas in just one translation unit. Add each new driver source to the project as you implement it. Use **Clean and Build Main Project**, then **Make and Program Device Main Project** with the lab programmer. Verify the build and the indicated checkpoint after each stage.
2. In Project Properties → XC8 Compiler → Define macros, set `_XTAL_FREQ=16000000` for every configuration you flash. Confirm the compiler invocation for **LCD.c** includes the define. Its header defaults to 64 MHz, which makes a row take roughly 8 ms on a 16 MHz chip.
3. In `config.h`, keep `FOSC = INTIO67` and `CCP2MX = PORTC1`. Change `PLLCFG = ON` to `OFF`. Select `WDTEN = SWON` and `WDTPS = 32` for a nominal 128 ms watchdog, and keep `SWDTEN` clear until Part C. At startup set `OSCCONbits.IRCF = 7`, select the internal oscillator and clear `OSCTUNEbits.PLLEN`. The instruction clock is 4 MHz. Verify it with the scheduler marker.
4. **Resolve the programmer and RB5 before flashing the final pin map.** The project starts with `LVP = ON`. The handout requires `LVP = OFF` to use RB5/PGM for accelerometer CS. The Curiosity HPC onboard programmer requires LVP enabled. Use the lab’s high-voltage-entry ICSP programmer for the specified mapping, or obtain the instructor’s pin assignment if the station only has the onboard tool. Keep RB6/RB7 and MCLR available for programming. [Microchip Curiosity HPC user guide, §3.1](https://ww1.microchip.com/downloads/aemDocuments/documents/MCU08/ProductDocuments/UserGuides/Curiosity-HPC-Board-Users-Guide-DS40001856.pdf#page=15)
5. At entry, snapshot `RCON` before clearing watchdog or reset history. Decode active-low causes from that snapshot (POR first, then BOR, watchdog timeout, RESET instruction, otherwise MCLR for the lab’s external reset). Restore the reset-status flags to their inactive values for the next boot. Initialize RAM every boot to DISARMED, zero motor request, neutral servo command, invalid sensor data/baseline, heartbeat unseen and ARM release unqualified.
6. With interrupts disabled and CCP1 off, preload safe output latches **before** setting their TRIS bits to output. Use the confirmed buzzer-off polarity. Only AN0 and AN1 remain analog. Disable analog mode explicitly on every digital pin and use bit or masked writes, especially on shared PORTD. Read inputs from PORT and write outputs to LAT.

| Pins | Configure for Lab 10 |
|---|---|
| RA0, RA1 | Analog inputs. Onboard POT1 is throttle. External 10 kΩ pot wiper is simulated battery. |
| RA2, RA3, RA4, RA5, RA6, RA7 | Digital outputs. Red fault LED, yellow low-battery LED, safety scope marker, heartbeat LED, RPM-mode LED, link-OK LED, respectively. Start low. |
| RB0, RB1/INT1, RB2, RB3 | ARM, E-STOP, MODE, ACK. Digital inputs with external 10 kΩ pull-ups. Pressed reads zero. |
| RB4, RB5 | Encoder B input and LIS3DH CS output. Preload CS high and use the specified pull-up. Leave onboard S1 alone. |
| RC0, RC1/CCP2, RC2/CCP1 | Servo signal initially low, encoder A input, motor IN1 initially low. Fit the 10 kΩ IN1 pull-down and ground IN2 so reset gives coast. |
| RC3, RC4, RC5 | SPI1 SCK output, SDI input, SDO output. Leave onboard S2 alone. |
| RC6, RC7 | EUSART1 TX and RX. Use 3.3 V logic, cross TX/RX, share ground, leave adapter VCC disconnected. |
| RD0, RD1 | Digital inputs for MSSP2 SCL/SDA with pull-ups to 3.3 V. |
| RD2, RD3, RD4–RD7 | LCD RS, EN, D4–D7. Course driver owns these outputs. LCD R/W stays grounded. |
| RE0, RE1, RE2 | Buzzer, green ARMED LED, optional task-time scope marker. |

Keep this pin map beside your initialization code. In particular, remove any old RC2 buzzer write, RB4 button poll, RA0 battery conversion, or Lab 9 whole-LED-bank update. Each would operate a different signal on the capstone board.

## 2. Part A scheduler and interrupt handlers

Use a small foreground dispatcher in `main.c`. Keep register transactions in drivers, the fault mask and output decisions in the supervisor, and formatting in the dashboard/telemetry code. For each input store value, validity and time of last successful update. Give requested and applied duty separate variables so the log describes what reached IN1.

| Owner | Program it this way | Interrupt work |
|---|---|---|
| Timer0 | Internal clock, 8-bit, prescaler assigned 1:16, load TMR0L = 6. Each count is 4 µs. | Low priority. Reload, clear TMR0IF, increment a volatile 32-bit millisecond counter. |
| Timer1 | Internal Fosc/4, 1:4 prescale, 16-bit reads enabled, count continuously at 1 µs/count. | Time task boundaries and supply the CCP2 capture clock. In 16-bit read mode read low then latched high. |
| INT1 | Digital RB1, falling edge, high priority. Also sample the physical pin so a button held at boot inhibits drive. | Immediate cut and sticky E-STOP, detailed in §4 below. |
| Timer2 and CCP1 | Reserve for Part B, C1TSEL selects Timer2 for PWM. | Hardware PWM needs no periodic ISR. |
| Timer3 | Reserve for Part B, internal Fosc/4, prescale 1:4. | High priority. Change RC0, reload next interval. |
| CCP2 | C2TSEL selects Timer1, capture every A rising edge on RC1. | High priority. Save capture, count edge, sample B. |
| EUSART1 | Asynchronous, 8-bit TX/RX, BRG16=1, BRGH=1, SPBRGH1=0, SPBRG1=34, SPEN/TXEN/CREN enabled. | Low priority. Receive bytes or feed TXREG1 when space is available. |

Initialize the LCD once before starting the scheduler (see §6). Set `RCONbits.IPEN`, configure source priority bits and clear pending flags before enabling the individual sources and both priority levels. In XC8 implement `void __interrupt(high_priority) high_isr(void)` and `void __interrupt(low_priority) low_isr(void)`. Test enabled sources and their flags, servicing INT1 first. Keep ISR work bounded. All bus transactions, LCD calls, formatting, control math and button timing run in foreground.

| Foreground job | Period | Work per dispatch |
|---|---:|---|
| Safety | 5 ms | First when due. Update guards, buttons, faults and outputs. Pulse RA4 around this work. |
| ADC | 10 ms | Acquire one throttle/battery pair and update confirmation counters. |
| IMU | 20 ms | Read one coherent XYZ sample. |
| Speed | 200 ms | Snapshot edges, measure elapsed time, update RPM and control request. |
| Barometer | 100 ms | Read/compensate one sample and advance baseline/filter. |
| UART | 100 ms | Publish one telemetry row. Drain incoming commands frequently enough to stop promptly. |
| LCD | 125 ms | Write one row, alternating rows. Each row refreshes every 250 ms. |

Use elapsed unsigned time or wrap-safe deadlines. Each trip through the dispatcher checks safety first, services pending stop events promptly, and runs at most one other due job before checking safety again. Advance deadlines by period and skip missed slots. Never run several back-to-back copies of a missed sample using the same reading. Toggle RA5 every 500 ms. Publish shared timestamps, counters and 16-bit servo commands using short critical sections that save and restore the relevant interrupt-enable state. `volatile` alone cannot prevent a torn read on this 8-bit MCU.

**First scope check.** Temporarily pulse a spare marker on each Timer0 interrupt and check the 1 ms spacing. Measure RA4 rising-edge spacing (5 ms nominal) and high width (safety execution time). Bracket each foreground job with Timer1 reads and retain its maximum elapsed microseconds. Use unsigned 16-bit subtraction only for intervals known to be below 65.536 ms. Extend Timer1 across overflow or combine it with a wrap-safe longer timebase for gaps that could exceed one revolution. Keep both a session maximum and a per-telemetry-window maximum for safety start-to-start gaps.

## 3. Acquire and qualify the analog inputs

1. Configure ADC with VDD/VSS references, right justification, ADC enabled. For example, Fosc/32 gives a 2 µs ADC clock at 16 MHz. Select a hardware acquisition interval such as 8 TAD (16 µs) and verify settling by sweeping one pot while holding the other fixed. Select AN0, start conversion, bound the wait for GO/DONE to clear, combine ADRESH/ADRESL. Repeat with fresh acquisition on AN1. On timeout invalidate that channel, inhibit drive and retry on schedule.
2. Convert each 10-bit reading to percent using a widened intermediate, e.g. `(uint32_t)raw * 100u / 1023u`. Clamp endpoints. Use the current throttle sample for idle detection. Log both percentages during independent sweeps and check threshold crossings against AN1 on the scope.
3. From each **new valid battery sample**, enter LOW at ≤35%, retain LOW through 40%, and clear LOW above 40%. Turn on RA3 in LOW and schedule a chirp on entry. At ≤20%, increment a saturating consecutive-sample counter. Reset it on any higher or invalid sample. The third consecutive qualifying sample sets CRITICAL and requests latched fault bit 2. Keep critical recovery blocked through 25%. Above 25%, recompute the live battery level with LOW hysteresis and leave the fault latched for ACK. Preserve the prior level inside the hysteresis band.
4. Give the buzzer a foreground state (on, inter-chirp silence, off) and a next-change timestamp. A refused ARM queues two distinct chirps. Advancing these states from safety passes keeps every button and deadline live during the sound.

## 4. Implement arming, fault latching and the only motor writer

Sample each button every 5 ms. Track raw candidate level, time since it changed and debounced level. After 20 ms stable, emit a one-shot press or release. Qualify initial released state from a real stable observation. At boot or recovery discard queued presses, require a stable ARM release, then a *new* debounced press. Process E-STOP on the first hardware edge independently of debounce.

Keep **live causes** (conditions still requiring correction) separate from **latched bits** (history since the last successful ACK). OR new bits into the latch even in FAULT. Protect shared read-modify-write and ACK clearing against INT1. Never clear a pending INT1 as part of ACK. Recheck RB1 and pending stop events inside the protected transition.

| Bit | Set the fault when | Evidence the live cause cleared |
|---|---|---|
| 0 | INT1 falls or RB1 is found pressed | E-STOP stably released |
| 1 | An X byte arrives | Stop command consumed. It is a one-shot event. |
| 2 | Three consecutive critical battery samples | Valid battery >25% |
| 3 | Last H is older than 1 s while ARMED | A current H has arrived |
| 4 | IMU sample older than 100 ms or WHO_AM_I wrong | Correct ID and fresh valid XYZ |
| 5 | Barometer sample older than 500 ms | Fresh valid compensated sample |
| 6 | Encoder motion missing under qualified drive in either mode | Restore the signal. One practical recovery policy is to require a new A edge by turning the unloaded shaft with drive off before ACK. Document and demonstrate this choice. |

At startup keep motion inhibited while waiting for the first readings. Start sensor-age deadlines when acquisition starts so absent hardware can time out even if it has never returned a sample. Keep a separate heartbeat-seen flag so time zero cannot pass the link guard. Baseline collection can legitimately take 2 s while pressure is already fresh.

- **DISARMED.** Hold IN1 low, request servo 1500 µs, green LED off. On a fresh ARM press require throttle <5%, current link (H within 1 s), valid inputs, fresh IMU and baro, ready pressure baseline, battery below critical severity, released E-STOP and empty fault latch. Enter ARMED only if every guard passes. On failure queue `#ARM_REFUSED,<reason>` and double chirp. Give a specific reason even for an arm attempt blocked by a latched critical battery or missing IMU.
- **ARMED.** Light RE1, accept the selected control mode, track throttle for servo. A fresh ARM press disarms. Faults take precedence over button events. Throttle <5% immediately requests zero drive on the next safety decision, including between RPM updates. Invalidate the old controller request on idle, disarm or fault so it cannot reappear after recovery.
- **FAULT.** Cut drive, command neutral, extinguish RE1, light RA2. A fresh debounced ACK can return only to DISARMED when all causes are clear, throttle <5%, ARM and E-STOP released. Consume an early ACK even if refused. A held ACK must never recover the system later. Clear latches and reset controller/arm qualification on successful recovery.
- **MODE.** On a debounced release before 1 s, cycle the four pages. Only while DISARMED, a hold reaching 1 s toggles DUTY/RPM once. Mark the hold consumed and suppress the page change at release. Freeze mode while ARMED. Drive RA6 for RPM and RA7 for a current link.

**Prevent a stale duty write after E-STOP.** Use one supervisor-owned foreground commit for *all* paths that can assert IN1. In Part A, CCP1 stays off and RC2 is GPIO. Its LAT can be high, so the INT1 handler must explicitly clear LATC2 as well. In Parts B/C, keep LATC2 preloaded low throughout PWM operation. The required fast path is disable CCP1 first, set sticky inhibit, OR bit 0, then acknowledge INT1. In the GPIO build, clear LATC2 immediately after disabling CCP1. Never call a formatter or wait for a foreground state change in the ISR.

```c
/* Foreground only. Compute counts and other guards before this short section. */
uint8_t saved_gieh = INTCONbits.GIEH;
INTCONbits.GIEH = 0;
if (state == ARMED && !fault_sticky && PORTBbits.RB1 && drive_requested) {
    /* Part A: LATCbits.LATC2 = 1.
       Part B/C: write the clamped counts and enable CCP1 PWM here only. */
} else {
    CCP1CON = 0;
    LATCbits.LATC2 = 0;
}
INTCONbits.GIEH = saved_gieh;
```

Here `drive_requested` requires valid current inputs and throttle ≥5% (and nonzero counts in the PWM build). Set sticky inhibit for every latched fault. Record zero applied duty immediately on shutdown, including an asynchronous INT1 cut. A pending edge is serviced when interrupts resume. Verify on the scope that RC2 falls and **stays** low, including across subsequent scheduler passes.

## 5. Bring up SPI1 and I²C2 independently

**LIS3DH on SPI1.** Reuse the bus transfer routine from Lab 7. The older notes describe an ICM-20948. Use the LIS3DH register map and output format for this lab.

1. Configure four-wire SPI master with the Lab 7 compatible clock polarity/phase (e.g. mode 3, idle high, sample on rising edge). Start at Fosc/16 = 1 MHz. For each byte write SSP1BUF, wait with a deadline for transfer complete, then read SSP1BUF. Hold RB5 low across command and all data bytes and release it on every exit.
2. Read register 0x0F using command 0x8F and a dummy transfer. Expect 0x33. An example configuration is CTRL_REG1 (0x20) = 0x47 for 50 Hz XYZ, and CTRL_REG4 (0x23) = 0x88 for coherent, little-endian, ±2 g high-resolution samples. Read back configuration.
3. For a new sample, check data ready and burst six bytes starting at OUT_X_L using command `0x28 | 0x80 | 0x40`. For each low/high pair assemble a 16-bit signed word, divide by 16 to recover the left-justified signed 12-bit value. In this configuration one count is nominally 1 mg. Recheck ID periodically so disconnected SPI returning all ones cannot keep the data fresh. Only advance last-good time on a successful new sample. At rest, rotate the board and verify gravity moves between axes with the correct sign. [ST LIS3DH datasheet](https://www.st.com/resource/en/datasheet/lis3dh.pdf)

**BMP280 on I²C2.** Keep the Lab 8 masked port initialization. Make RD0/RD1 digital inputs, set SSP2STAT = 0x80, SSP2ADD = 39, SSP2CON2 = 0 and SSP2CON1 = 0x28 for 100 kHz master. CSB high enables I²C. SDO low selects 7-bit address 0x76 (high selects 0x77).

1. Implement a burst read as START, address+W, register, repeated START, address+R, receive bytes, ACK each except NACK the last, STOP. Check ACKSTAT after every transmit. Apply a short **overall transaction deadline** to start, idle, transfer, ACK and stop waits. On collision, NACK or timeout, attempt a bounded STOP, release/reinitialize MSSP2 and retry on a later dispatch. Split longer init/retry sequences across dispatches if necessary. Never spin until SDA comes back.
2. Check ID 0xD0 = 0x58. Write 0xB6 to 0xE0, allow reset to finish, check that status.im_update cleared, then read 24 calibration bytes from 0x88. Decode little-endian T1/P1 as unsigned and the other coefficients as signed 16-bit. In sleep mode write CONFIG (0xF5) = 0x00, then CTRL_MEAS (0xF4) = 0x57 for the Lab 8 oversampling settings.
3. Read six bytes starting at 0xF7. Pressure uses the first three and temperature the next three. For each, assemble `((uint32_t)b[0] << 12) | ((uint32_t)b[1] << 4) | (b[2] >> 4)`. Run Bosch integer temperature compensation first to obtain `t_fine`, then the **32-bit pressure routine returning Pa**. Check its zero-divisor guard, sensor range (30,000–110,000 Pa and −40 to 85 °C), and transfer status before publishing. Keep last-good timestamps through failed reads. [Bosch BMP280 datasheet and compensation routines](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmp280-ds001.pdf)
4. While DISARMED and stationary accumulate **20 valid** pressure samples in a 32-bit sum, one per 100 ms dispatch. Set P0 to their mean and mark baseline ready. A DISARMED Z command invalidates the baseline, resets sum/count and starts a fresh collection. Retain the established P0 across ordinary reads and bus recovery.
5. Compute `h_raw_cm = round(4433000 * (1 - (P/P0)^0.1903))` using a fractional pressure ratio (`powf` in C, where `^` means XOR). Seed the filter from the first raw altitude after each calibration. For example, update `filtered += beta * (raw - filtered)`, with 0 < beta ≤ 1. Select beta from rest noise and response at the 100 ms sampling period. Log both signed values. Moving from bench to floor should give negative altitude. Time the math on the PIC.

## 6. Implement the dashboard and PC link

Call `ANSELD &= 0x03;` then `LCD_init();` once before starting periodic work. Although the earlier notes use different API names, the included files expose the following calls. Put the wrapper in your application and leave the course source intact.

```c
static void WriteLCDLine(uint8_t row, const char *text)
{
    char padded[17];
    snprintf(padded, sizeof padded, "%-16.16s", text);
    LCD_cursor_set(row, 1);
    LCD_write_string(padded);
}
```

Include `LCD.h` and `<stdio.h>`. Format into a separate 17-byte row buffer. Test the widest values so truncation never hides a sign or a required field. Alternate row 1 and row 2 every 125 ms. Pad each row on page changes. Keep interrupts enabled during LCD writes and avoid periodic clears. Pulse RE2 around a row write and expect about 2.1 ms. Use signed integer formatting for mg/altitude and explicit sign plus absolute magnitude for decimal metres, including values between −1 m and 0 m.

| Page | Row 1 | Row 2 |
|---|---|---|
| Status | State, mode, battery % and N/L/C | Fault hex, throttle %, heartbeat +/−. In FAULT show the lowest numbered latched fault name and ACK prompt. |
| Motor | Target and measured output RPM | Applied duty to 0.1%, commanded servo µs |
| Baro | Signed relative altitude in m | Pressure in Pa, baseline readiness |
| IMU | Signed X and Y in mg | Signed Z and tilt degrees, e.g. pitch from atan2(x, sqrt(y²+z²)) converted to degrees. Widen before squaring. |

Use `----` on the LCD for unavailable/stale fields, including altitude during calibration. Keep the dashboard updating during faults.

**UART transmit.** Allocate a TX ring of at least 128 bytes with separate producer/consumer indices. Size it for the longest complete line including newline and any reserved empty slot (e.g. 256 bytes). Foreground formats into a bounded buffer, checks the `snprintf` return for truncation and checks free space for the **entire line**. Copy into free slots, publish the head and enable TXIE atomically against the TX ISR. On insufficient space drop the whole telemetry row and increment cumulative `drops`. The TX ISR writes one byte to TXREG1 per ready interrupt and disables TXIE when empty. Keep long copies outside interrupt masks. Schedule boot/event lines so they are sent intact and in order.

**UART receive.** On RCIF read RCREG1 into a small RX queue. On OERR cycle CREN off/on and drain/discard bad input, including framing-error bytes. Bound the amount drained on each pass. Ignore CR/LF. Consume H to refresh the heartbeat, X to immediately request a latched remote stop, ? to queue a comment line with state/faults/mode/firmware version, and Z to request a disarmed baseline reset. Timestamp H at reception or service the queue promptly. A stalled TX path must never delay stopping.

First send `#RESET,<cause>` and the following literal header. Then produce one 18-field row every 100 ms. Use ms since reset, D/A/F, DUTY/RPM, two hex fault digits, integer percentages, N/L/C, Pa, signed cm, signed mg, µs, applied tenths of percent, target/measured shaft RPM, cumulative drops and window maximum gap in µs.

```text
t_ms,state,mode,faults,thr,batt,blvl,p_pa,alt_cm,ax,ay,az,servo_us,duty_x10,rpm_tgt,rpm,drops,gap_us
```

Emit `---` for stale sensor fields. Choose and document `alt_cm` as filtered altitude. To collect F7 and timing evidence with this fixed schema, add timestamped comment lines such as `#ALT,t_ms,raw_cm,filtered_cm` on baro updates during the altitude run, and `#TIMING,...` with named task maxima and all-time gap on status request. Include encoder direction in a diagnostic line. Preserve the per-row gap maximum until a row carrying it is successfully queued.

**Host checkpoint.** Save the Python program in Appendix A as `host.py`, preserving Python indentation across the PDF page break. Install pyserial with `python3 -m pip install pyserial`. Run `python3 host.py /dev/ttyUSB0 final_demo.csv` (Windows example: `python host.py COM5 final_demo.csv`). Select the station’s port, then reset the PIC with the logger open. H arrives every 250 ms. Type a command then Enter: p pauses H, r resumes it, x stops, z re-zeros, ? requests status, q closes the file. Read the outer CSV with a CSV parser, then split its quoted `pic_line` on commas. Keep comment events for diagnosis and plot only numeric records of the appropriate type. Verify 18 fields, ten rows per second, and a matching time for each auxiliary measurement.

**Part A exit test.** With supplies still disconnected, arm at idle after the link and sensors qualify, raise throttle and verify GPIO RC2 high. Trigger on RB1 falling and capture RC2 going low. Hold ARM through reset, try each failed arm guard and exercise ACK while holding ARM. Pull BMP SDA and restore it. RA4 must continue pulsing throughout. Correct failures before adding PWM.

## 7. Part B motor PWM, servo pulses and encoder capture

Follow these steps in order. Use a bench configuration with the unpowered actuators for waveform tests. Keep the ARM/E-STOP interlock in the signal path during those tests.

1. **Measure IN1 with VM disconnected.** Keep CCP1 disabled and LATC2 low. Select Timer2 for CCP1, single-output PWM on P1A/RC2, prescale 1:1 and PR2 = 199. Zero CCPR1L and duty low bits, start Timer2, and let the supervisor enable PWM on a permitted nonzero request. The period is `4 × (PR2 + 1) / Fosc = 50 µs`. With IN2 grounded the high interval drives forward and the low interval lets the motor coast.
2. **Implement DUTY mode.** Store the permitted cap in tenths of percent (1000 = 100%). Set it from the motor label, VM and instructor limit. The handout’s examples are 1000 for a 12 V motor at 12 V, or 660 for a 6 V motor at 9 V. For throttle ≥5%, request `(uint32_t)thr_pct * cap_x10 / 100u`. Clamp to the cap, then compute `counts = ((uint32_t)duty_x10 * 800u + 500u) / 1000u`. Also cap counts at the greatest whole count permitted by the limit. Inside the guarded commit, load `CCPR1L = counts >> 2` and `CCP1CON = 0x0C | ((counts & 3u) << 4)`. Keep LATC2 low underneath PWM. Use the supervisor’s off branch at zero. Report applied tenths from the counts actually committed.
3. Check 0% (steady low), 25% (12.5 µs high), 50% (25 µs), 75% (37.5 µs) and full scale (steady high), up to the station’s cap. For a capped configuration, scope the highest permitted command as well. A scope measures frequency at intermediate duties. Acceptance is 20 kHz ±2% and high time within ±1 µs.
4. **Measure RC0 with the servo unplugged.** Run Timer3 with 1 µs ticks and 16-bit buffered writes. In the high-priority overflow handler, alternate rising and falling edges. At the rising edge take a single coherent copy of the requested width, using 1500 µs if a sticky fault, pressed E-STOP or disarmed state is present. Save it as the width for this frame, set RC0 high and schedule that many ticks. At the falling edge drive RC0 low and schedule `20000u - frame_width_us`. For each interval load the two’s complement of the tick count (high byte then low byte) and acknowledge the flag. Keep work near each edge short and repeatable. Check for systematic ISR/reload delay with the scope and compensate if needed. A foreground width update partway through a pulse takes effect at the next frame.
5. In ARMED map throttle to `1000u + 10u * thr_pct` µs. Verify 1000, 1500 and 2000 µs plus a 20 ms frame before connecting the SG90 to its separate 5 V supply. With the horn unloaded, determine the endpoints that move freely, then clamp armed commands to those measured values. Verify neutral at 1500 µs and log the command selected for the frame.
6. **Measure encoder CPR with VM still disconnected.** Supply the encoder at a supported voltage and verify both PIC input signals swing 0–3.3 V. Set RC1 and RB4 to digital inputs. With CCP2MX on RC1, set CCP2 capture mode to `0b0101` (every rising edge), clear CCP2IF and enable its high-priority interrupt. Read CCPR2L/H for the captured Timer1 value, increment a volatile unsigned 16-bit edge total, record RB4 as direction and clear CCP2IF. Turn the output shaft 10 turns in one direction. From start/end snapshots compute `CPR = delta_edges / 10.0`. Retain fractional CPR or the integer ratio edges/10. Check against motor-shaft A pulses/rev × gear ratio. Record which B level corresponds to forward.
7. At each speed update take an atomic snapshot of the edge total and a consistent millisecond timestamp. Compute unsigned differences from the preceding snapshot. For nonzero elapsed time, `rpm = 60000 × delta_edges / (CPR × delta_ms)`. Widen before multiplying. A 16-bit count delta is valid across rollover if fewer than 65,536 edges occur per window. Timer1’s raw capture value alone cannot time a 200 ms window. Compare with the scope at three duties using `60 × frequency_A / CPR`. One edge corresponds to `300 / CPR` RPM in a 200 ms window.
8. **Motor power sign-off.** Show the instructor the required prelab, Part A interlock/E-STOP traces, PWM and servo measurements, and hand-turn CPR. Clamp the unloaded motor, check the 100 µF capacitor at VM/GND, common ground, separate motor return, selected VM/cap and initial 1 A supply limit (§3 of the PDF). Connect VM only after sign-off and begin at low duty.
9. **Program encoder-loss detection in both modes.** Measure the minimum duty at which the motor reliably starts and the longest A-edge spacing at the lowest steady speed. Store that duty, a startup grace interval (the handout suggests 300 ms), and a validation window three times the measured spacing. On the first crossing up to reliable-start duty, record the crossing time and current edge sequence. On each 5 ms safety pass check for a new edge and update its last-seen time on a millisecond or extended timebase. During grace allow startup. After grace latch bit 6 if the last edge is older than the validation window, or if no edge has arrived for that window since startup. Reset monitoring below the duty threshold or on disarm. A changed duty above threshold must not restart grace. Pull the encoder A logic jumper during steady drive to test the deadline. Leave the shaft free.

## 8. Part C closed loop and watchdog

**Collect the feedforward table first.** In DUTY mode log at least five applied duties spanning reliable start to cap, holding each for ≥3 s. Average the steady portion at each duty and store pairs of output RPM and applied duty. Record VM, cap, reliable-start duty, edge spacing and highest stable RPM with the baseline. Each depends on the actual bench motor.

1. While DISARMED, hold MODE ≥1 s and check D4. Release, arm at idle and confirm a short MODE press still changes the page. Map throttle to `rpm_tgt = (uint32_t)thr_pct * rpm_max / 100u` with zero target below 5%. Use the last measured stable RPM as the upper bound.
2. At the 200 ms speed update, locate adjacent table entries bracketing the target. For entries (r0,d0) and (r1,d1), calculate `ff = d0 + (target-r0)*(d1-d0)/(r1-r0)`. Use strictly increasing RPM breakpoints, signed wide intermediates, and an explicit lower endpoint (e.g. zero RPM/zero duty). Clamp at the upper endpoint. A target below reliable running speed may be unattainable. Use measured stable setpoints for D14.
3. Calculate `error_rpm = target - measured` as a signed value. In percent duty, compute `request = clamp(ff_pct + Kp * error_rpm, 0, cap_pct)`. If storing duty in tenths, multiply the correction in percent by 10 before adding it to a tenths-unit feedforward term. Saturate before converting to unsigned. Only the safety commit writes CCP1. The 5 ms supervisor overrides the controller at idle or on a fault even if the next control update is 199 ms away.
4. Record two setpoint steps and a return to idle, each held ≥5 s, first with Kp = 0. Increase Kp in small steps and repeat the same sequence for the final gain. Plot target, measured RPM and applied duty. For each step measure rise time, peak overshoot and signed steady error. For an unsaturated operating point estimate local slope `m = ΔRPM/Δduty_pct` from the baseline. If pure feedforward leaves error e0, predict `e_ss ≈ e0/(1 + m*Kp)`. Compare with the final-gain CSV at that target. Report saturation separately because the slope estimate assumes the requested correction can be applied.
5. **Enable the watchdog last.** Set SWDTEN after slow boot initialization. At each dispatcher pass initialize a local `safety_ran` flag false and set it only when the safety task completes. Execute `CLRWDT()` only at the end of such a pass. Supply a documented test trigger, e.g. an otherwise unused UART byte that makes the foreground execute `for (;;) { }`. If using a byte, add its mapping to the Appendix A keyboard command table. Trigger with the logger running. Verify the reset line says WDT, IN1 returns low and held ARM cannot restart the motor. Repeat MCLR and cold POR tests after the WDT test to verify reset flag handling.

## 9. Run the integrated acceptance checks

Keep the host logging through the demo. Save measured values and scope traces at the time of the test. Use the handout’s Appendix B sheet for the TA.

| Demo | What to exercise and record |
|---|---|
| D1–D2 | Confirm 3.3 V ±0.1 V, clamp, capacitor and limits. Press reset with host running. Check MCLR reset line first, header second, 10 Hz telemetry, four readable LCD pages and stale placeholders. |
| D3–D4 | Sweep pots independently through both threshold pairs. Rotate two IMU axes and check sign and gravity magnitude. With the board still and DISARMED send Z, wait for baseline ready, then lower to the floor and return. |
| D5–D6 | Cold boot with ARM held and throttle at maximum. Scope IN1 low. With other guards healthy, separately try throttle at 20%, critical battery, heartbeat paused beyond 1 s and missing IMU. Verify specific refusal messages and two chirps. |
| D7–D9 | Capture PWM with VM off, then verify servo pulse ±10 µs, frame 20 ms ±1%, jitter ≤20 µs peak-to-peak under full load. Compare hand-turn CPR to label (±2% or explained), measured RPM to scope (±3% at three duties). |
| D10–D11 | With motor at 50% if permitted, servo moving and dashboard active, trigger CH1 on RB1 falling, CH2 on IN1. Final IN1 low within 1 ms, servo neutral next frame. Repeat with CH1 on the AN1 wiper crossing 0.66 V at 3.3 V VDD. IN1 low within 50 ms. |
| D12–D13 | Test E-STOP, X, heartbeat loss and encoder loss individually. Restore the cause, set throttle idle, check held ARM blocks ACK, then release and press ACK afresh. Verify DISARMED before a separate ARM press. Disconnect SDA for 2 s and recover bit 5 through a valid read and ACK. Pull encoder A on the logic side and compare bit 6 latency with the documented window. |
| D14–D15 | Save the two speed steps and idle at both gains. Force the foreground hang and save the WDT boot event and safe output trace. |
| D16–D17 | Under simultaneous motor, servo, SPI, I²C, LCD and UART activity, verify every gap_us ≤15,000 and cumulative drops = 0. Capture RA4 width and period. Be ready to explain coast, duty vs RPM, rising-A CPR, the atomic commit and where the watchdog is serviced. |

If the safety gap is too long, pulse RE2 around individual jobs and compare their worst times with the gap. Check for both LCD rows in one pass, the LCD clock macro, floating-point formatting, bus wait loops and a dispatcher that runs all due tasks before returning to safety. If UART drops climb, measure the longest formatted line and ring occupancy while TX is draining. If pressure disappears after LCD activity, search application code for whole-register writes to LATD, PORTD, ANSELD or TRISD.

For the report, retain the baseline, step-response and full-demo CSV logs. Capture PWM (F1), servo jitter (F2), E-STOP and battery shutdown (F3/F4), and the loaded RA4 trace (F8). Generate F5/F6 from the baseline and step data. For F7 leave the board still for 60 s after baseline acquisition, log raw and filtered cm with timestamps and calculate both standard deviations. Record worst execution time for every task. Clean and build the final configuration, resolve or explain warnings, then clean build outputs before packaging the project, report PDF, logs and named PNGs as specified in §12 of the handout.

### Using this implementation at the bench

Build ten.X with MPLAB X **Clean and Build** or run `make clean && make`. The stage and station settings are in `bench.h`. The default is Part A (`LAB_STAGE=1`). Disconnect VM and servo power for this GPIO test. The final RB5 pin map uses LVP off. Select the station's high-voltage-entry ICSP tool in Project Properties before programming. Verify the default active-high RE0 buzzer polarity against the module.

- **Part B** uses `LAB_STAGE=2`. Enter the permitted `DUTY_CAP_X10` to enable PWM. The shipped cap is zero. Start with VM disconnected. Use `?` before and after ten hand turns and enter the change in `#ENC,edges` as `EDGES_IN_TEN_TURNS` (subtract modulo 65536). B is the sampled direction level. Record which level means forward on this motor. Set the measured free-travel servo limits. During commissioning, zero start-duty or spacing values leave the encoder-loss test inactive. Enter both measurements before D12/D13. Recovery from bit 6 requires a new rising A edge with drive off, followed by an idle, released ARM and fresh ACK.
- **Part C** uses `LAB_STAGE=3`. Append at least five measured, increasing RPM/duty pairs to the zero endpoint in `MOTOR_CURVE`, using shaft RPM and tenths of a percent. The last point sets maximum target RPM. Select the first trial with `KP_X1000=0`. For the final trial, enter 1000 times the gain in percent duty per RPM. For example, a gain of 0.05 would be entered as 50. The firmware refuses RPM arming until the curve, CPR and encoder-loss settings are populated and valid.
- Run `python3 host.py PORT final_demo.csv` with pyserial installed. Reset the board after opening the logger. Commands are `p` / `r` for heartbeat pause/resume, `x` for remote stop, `z` for a disarmed pressure zero, `?` for status/timing/encoder diagnostics and `q` to quit. In Part C, `w` deliberately hangs foreground for the watchdog reset test.
- Keep the board stationary during the initial 20-sample pressure zero and after `z`. The CSV field `alt_cm` is filtered altitude. Each `#ALT` record carries the acquisition timestamp and raw and filtered centimetres. The starting filter coefficient is 0.25. Select the final value from the bench data. `#TIMING` reports microseconds. RE2 marks LCD row writes unless `SCOPE_TICK` selects the Timer0 pulse.

XC8 3.10 warns about unused course LCD routines and the digit-to-character conversion in `LCD_write_variable`. The application uses the LCD string API. Stage-dependent constant settings can also produce XC8 diagnostic 759 when the compiler removes an unused condition.

For timing acceptance, compare RA4 on the scope with `gap_us`. In the installed MPLAB X 6.35 simulator, Timer1 advanced once per instruction cycle with T1CON reading 0x23. The simulator stopwatch showed four times fewer microseconds than the Timer1 count at the 4 MHz instruction clock. The firmware uses the specified 1:4 hardware prescaler. Bench traces are needed for D8, D10, D11 and D16.
