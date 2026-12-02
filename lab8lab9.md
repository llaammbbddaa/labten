# ECE 3301 — Lab 10 Instructions File
**Microcontrollers with Drone Examples | PIC18F46K22 | Fall 2026 | Instructor: Sasoun Torousian**

> **Purpose of this file.** Lab 10 builds on the same firmware, hardware, and engineering rules as Labs 8 and 9. This file captures that context in one place so work on Lab 10 starts from the real project state, not from guesses. Sections 1–10 are carried-forward context. Section 11 is where the Lab 10 handout specifics go once they are known. Section 12 lists values only the student's own project can supply.

---

## 1. Project in one paragraph

A small drone flight-controller built up lab by lab on a **Microchip Curiosity HPC (DM164136)** with a **PIC18F46K22** (40-pin DIP, 40-pin socket), programmed in **MPLAB X / XC8**. The progression so far:

```
Digital I/O → Timing and Scheduling → Safety State Machine → Interrupt-Driven Events
→ SPI: ICM-20948 IMU (Lab 7)
→ I2C: BMP280 pressure → altitude → filter → vertical state → fault handling → LCD dashboard (Lab 8)
→ ADC: battery monitor (simulated 3S LiPo) → supervisor → LEDs/buzzer/flight_enable (Lab 9)
→ Lab 10: (see Section 11)
```

The recurring theme: the MCU does many jobs at different rates, **never blocks**, never trusts unverified data, fails safe, and every threshold/constant is **justified by measurement or calculation**, not copied.

---

## 2. Hardware and power rules (carry forward unchanged)

| Item | Rule |
|---|---|
| Board jumper | **J45 on 3V3.** Measure the TVDD test pad: must read ~3.3 V before connecting anything. |
| PIC supply | 3.3 V. PIC pins are **not 5 V tolerant**. Never put more than VDD on any PIC pin. |
| Oscillator | Internal, **16 MHz**. `FOSC = INTIO67` so RA6/RA7 are I/O. |
| `_XTAL_FREQ` | Defined **project-wide** as `_XTAL_FREQ=16000000` (Project Properties → XC8 Compiler → Preprocessing and messages → Define macros). **Never** `#define` it in `main.c`. |
| Config bits | **LVP = ON** (the on-board programmer only uses low-voltage programming). |
| Sockets | PIC18F46K22 in the **40-pin socket**; **28-pin socket empty**; **both mikroBUS sockets empty** (a Click board loads RD0–RD3 and RC3/RC4). |
| BMP280 | Powered from the fixed **3V3** pin (never TVDD with J45 on 5V). CSB high. SDO to GND → I²C address 0x76. I²C pull-ups to 3.3 V only (never 5 V). |
| LCD | VDD from a **5V** header pin (unless the module is rated 3.3 V). **R/W tied permanently to GND** (write-only; the LCD must never drive 5 V into the PIC). V0 from a 10 kΩ pot. D0–D3 not connected. |
| Ground | PIC, BMP280, LCD, and all other parts share one ground. |
| Do not use | **RB6/RB7** (PGC/PGD), **RB5** (LVP), **RE3** (MCLR), **RC5/S2** (IMU SDO1 — do not press S2). |
| Compiler | In XC8 project properties set **float and double to 32-bit**. |

### Pin map (all labs so far)

| Signal | PIC pin | Hardware | Lab |
|---|---|---|---|
| BMP280 SCL / SDA | RD0 (SCL2) / RD1 (SDA2) | I²C on **MSSP2**, 100 kHz | 8 |
| LCD RS, E | RD2, RD3 | HD44780 | 8 |
| LCD D4–D7 | RD4–RD7 | HD44780, 4-bit mode | 8 |
| ICM-20948 SPI | RC3 (SCK), RC4 (SDI), RC5 (SDO) on **MSSP1** | Chip-select = whatever Lab 8 used | 7/8/9 |
| Simulated battery | RA0 / AN0 | On-board **POT1** (do not add a second pot to RA0) | 9 |
| Experiment input | RA1 / AN1 | External 10 kΩ pot + series R (**to 3V3, never 5V**) | 9 Part 2 |
| Bit display | RA4–RA7 | On-board LEDs D2–D5 (D2 = RA4, D5 = RA7) | 9 |
| View/filter button | RB4 | On-board **S1** (clear its ANSEL bit) | 9 |
| Green / Yellow / Red LED | RE0 / RE1 / RE2 | External LED + 330 Ω (clear ANSEL bits) | 9 |
| Buzzer | RC2 | Active buzzer, 3.3 V logic (check polarity; transistor if it needs 5 V or more current) | 9 |

**Conflict rule:** if safety I/O from earlier labs already uses RE0–RE2, RC2, or RA4–RA7, move **only the conflicting signals** and record the change in a source comment.

### Port-configuration rules
- PORTD/PORTA/PORTE/PORTC pins with analog capability power up **analog**. Clear the ANSEL bit for every digital pin in your own init. Never rely on reset defaults. A pin left analog reads as 0.
- **Always use bit operations** on `TRISx`, `ANSELx`, `LATx`. **Never write `TRISD =`, `ANSELD =`, `TRISC =`, or `ANSELC =` as whole bytes** after the drivers have run, or you undo `LCD_Init()` / I²C / SPI setup.
- `LCD_Init()` configures RD2–RD7 and never touches RD0/RD1. `I2C_Init()` does `ANSELD &= ~0x03; TRISD |= 0x03;`. They may be called in either order.

---

## 3. Firmware architecture (the structure every lab reuses)

### 3.1 Non-blocking scheduler
- **One 1 ms timer tick** (the Lab 8 timer; do **not** add a second timer).
- The timer ISR only increments counters and sets task flags. The **main loop** does all work.
- Flags shared with ISRs are `volatile`. Use `uint16_t` counters so periods can change without overflow.

```c
static uint16_t sensorCounter = 0, stateCounter = 0, lcdCounter = 0;
if (++sensorCounter >= 50)  { sensorCounter = 0; sensorTask = 1; }  // 20 Hz
if (++stateCounter  >= 100) { stateCounter  = 0; stateTask  = 1; }  // 10 Hz
if (++lcdCounter    >= 250) { lcdCounter    = 0; lcdTask    = 1; }  //  4 Hz
```

### 3.2 Task rates

| Task | Period | Rate |
|---|---|---|
| System tick | 1 ms | 1 kHz |
| ADC conversion start (Lab 9) | 1 ms tick, one conversion per tick if ADC idle | up to 1 kHz |
| BMP280 read + altitude + filter | 50 ms | 20 Hz |
| Vertical-state update | 100 ms | 10 Hz |
| LCD update | 250 ms | 4 Hz |
| LCD page change | 2 s (every 8 LCD updates) | 0.5 Hz |
| Buzzer pattern (CRITICAL) | 200 ms on / 800 ms off, from the 1 ms tick | 1 Hz |
| SENSOR_FAULT BMP280 retry | every 1 s (every 20th sensorTask) | 1 Hz |

### 3.3 ISR rules
- **ISR may:** clear flags, increment counters, set task flags, record urgent events, and (Lab 9) collect an ADC result into sum/min/max and publish every 16 samples.
- **ISR must not:** touch the LCD, do I²C/SPI, calculate altitude, run long loops, use blocking delays, or do floating-point math.
- **Only the LCD driver and bounded I²C/SPI transactions may block.** No `__delay_ms()` loops of your own in the running system.
- `LCD_Init()` (~60 ms) is acceptable once at startup only.

### 3.4 Main loop shape

```c
void main(void)
{
    System_Init();     // oscillator, ANSEL/TRIS, LEDs and safety I/O from earlier labs
    LCD_Init();
    I2C_Init();
    ADC_Init();        // Lab 9
    Timer_Init();
    if (BMP280_Init()) systemState = SYS_CALIBRATING; else systemState = SYS_SENSOR_FAULT;
    Enable_Interrupts();

    while (1)
    {
        ProcessSafetyEvents();      // always runs, every system state
        BatterySupervisor();        // Lab 9: runs beside the safety events
        if (sensorTask) { sensorTask = 0; SensorTask(); }
        if (stateTask)  { stateTask  = 0; if (systemState == SYS_RUNNING) UpdateVerticalState(); }
        if (lcdTask)    { lcdTask    = 0; UpdateFlightDashboard(); }
    }
}
```

### 3.5 Code-organization expectations
Separate hardware drivers from application logic. Do not put the lab inside `main()`. Section order: Config bits → Includes/defines → Enums → Globals → I²C → BMP280 → LCD (provided, not copied) → Calibration/altitude/filter → Vertical state → Dashboard → Timer/ISR → Init → Main. Use enum names, never magic numbers like `verticalState = 2;`.

---

## 4. Lab 8 recap — Drone Altitude & LCD Flight Dashboard

### 4.1 I²C (MSSP2 master, 100 kHz)

```c
void I2C_Init(void)
{
    ANSELD &= ~0x03;  TRISD |= 0x03;                 // RD0, RD1 digital inputs (bit ops!)
    SSP2STAT = 0x80;                                  // SMP=1: slew control off (100 kHz)
    SSP2ADD  = (_XTAL_FREQ / (4UL * 100000UL)) - 1;   // 16 MHz → 39, 64 MHz → 159
    SSP2CON1 = 0x28;                                  // SSPEN=1, I2C master
    SSP2CON2 = 0x00;
}
```
- **Every wait loop has a timeout** (`I2C_TIMEOUT_COUNT 10000u`, bounded counter in `I2C_WaitIdle()`). Start / RepeatedStart / Stop / Write / Read **return a status**. A write with `SSP2CON2bits.ACKSTAT == 1` is a failure.

### 4.2 BMP280
- Address: `BMP280_ADDR7 0x76`, `WRITE = (ADDR7<<1)|0 = 0xEC`, `READ = (ADDR7<<1)|1 = 0xED`. If ID reads fail, check SDO wiring and try 0x77.
- ID register 0xD0: **0x58** = BMP280 (continue), **0x60** = BME280 (works, tell instructor), 0xFF/timeout = no device, 0x00 = SDA stuck low.
- Settings: normal mode, osrs_p ×16, osrs_t ×2, t_sb 0.5 ms, **IIR filter off** (you build your own filter). `CONFIG = 0x00`, `CTRL_MEAS = 0x57`.
- Init sequence: read ID → soft reset (0xB6 to 0xE0, wait ~2 ms) → wait `im_update` = 0 → burst-read 24 calibration bytes at 0x88 → **write config (0xF5) first** → write ctrl_meas (0xF4).
- Calibration is **little-endian** (LSB at the lower address). `dig_T1`, `dig_P1` are `uint16_t`; the rest `int16_t`.
- Raw data: **one 6-byte burst read** of 0xF7–0xFC (MSB first, 20-bit). **Cast to `uint32_t`** before shifting (XC8 `int` is 16 bits):
  `adc_P = ((uint32_t)b[0] << 12) | ((uint32_t)b[1] << 4) | (b[2] >> 4);`
- **Order is mandatory:** ReadRaw → compensate temperature (sets `t_fine`) → compensate pressure. Floating-point datasheet compensation is used.
- Sanity check every sample: pressure **30 000–110 000 Pa**, temperature **−40 to 85 °C**; out of range counts as a sensor fault.
- Do not use a large sensor library that hides the communication.

### 4.3 Altitude, calibration, filter

```c
h = 44330.0f * (1.0f - powf(p / pRef, 0.1903f));        // ~ -0.083 m/Pa near sea level, so 1 Pa ≈ 8 cm
```
- **Reference pressure** is measured locally (not 101325 Pa): discard first 5 samples (`N_DISCARD`), accumulate next 32 (`N_CAL`) using the **difference-from-first-sample** method (`sum += p - pFirst; Pref = pFirst + sum/N`) to avoid float resolution loss. Track min/max; if `max − min > CAL_MAX_SPREAD_PA` (start ≈ 5 Pa), restart. **Never update Pref after calibration.**
- Calibration is **non-blocking**: it is system state `SYS_CALIBRATING` driven by `SensorTask()` every 50 ms (~1.9 s total). LCD shows `CALIBRATING...` / `KEEP STILL n/32`, then `READY` for ~1 s.
- **Filter:** first-order EMA, `filteredAltitude = alpha*filteredAltitude + (1-alpha)*rawAltitude;` with `τ = −T / ln(α)` at T = 50 ms. Pick α **experimentally**.

### 4.4 System state and vertical state

```c
typedef enum { SYS_CALIBRATING, SYS_RUNNING, SYS_SENSOR_FAULT } SystemState;
typedef enum { GROUND, CLIMB, HOLD, DESCEND } VerticalState;
```
- `SensorTask()` by state: CALIBRATING → read + accumulate; RUNNING → read → altitude → filter (any error → fault); SENSOR_FAULT → every 20th call (1 s) retry `BMP280_Init()`, on success go to CALIBRATING.
- **Δh window:** ring buffer of the last 5 filtered altitudes at 100 ms (`DH_WINDOW_STEPS 5` = 500 ms window).
- **Deadband with hysteresis + confirmation:** `CLIMB_ENTER_M > CLIMB_EXIT_M`, `DESCEND_ENTER_M > DESCEND_EXIT_M`, `CONFIRM_STEPS 2` consecutive updates to enter; `GROUND_BAND_M` distinguishes GROUND (`|alt| < band`) from HOLD.
- Thresholds come from **data**: record stationary min/max Δh (30 s on the bench) and typical motion peak Δh; ENTER ≈ 1.5× stationary extremes and ≈ 0.5× motion peak; EXIT ≈ half of ENTER; GROUND_BAND larger than slow drift. A third debug page shows `dH min` / `dH max`.
- If there is no gap between noise and motion, change the design: larger α, longer Δh window, or higher oversampling (already at max) — and state the cost of each.

### 4.5 BMP280 fault handling
- ID fail at startup, I²C timeout/NACK while running, or sanity-check failure → `SYS_SENSOR_FAULT`. LCD shows fault screen (`BMP280 FAULT` / `ID=0xFF EXP 0x58`). Safety events and timer keep running. Retry once per second; success → recalibrate. Disconnecting SDA while running must **never hang** the system.

### 4.6 Provided LCD driver (`lcd.c` / `lcd.h`) — **DO NOT MODIFY**
| Function | Notes |
|---|---|
| `LCD_Init()` | ~60 ms, once at startup |
| `LCD_PrintLine(row, str)` | Full 16-char line, padded/truncated. **Use this for the dashboard.** ~1.1 ms |
| `LCD_SetCursor(row, col)`, `LCD_Print(str)`, `LCD_Char(c)` | Low-level; `LCD_Print` does not pad |
| `LCD_Clear()` | 3 ms, flickers — **never in a periodic task** |
| `LCD_Command(cmd)` | Raw instruction; shouldn't be needed |

- Main loop only, never from an ISR. Wiring fixed: RS = RD2, E = RD3, D4–D7 = RD4–RD7, R/W = GND.
- Format each line with `snprintf` into a **17-byte** buffer (`char line[17]`) then `LCD_PrintLine`. `%f` handles negatives. Be prepared to **explain how the driver works** (write-only/fixed delays, 60 µs vs 37 µs reasoning, nibble sequence, init by instruction, DDRAM 0x00 / 0x40).
- Dashboard cost: two lines ≈ 2.2 ms every 250 ms (< 1 % CPU).

### 4.7 Lab 8 dashboard pages
Page 1: `ALT: 1.24 m` / `STATE: CLIMB`. Page 2: `P: 97845.2 Pa` / `T: 24.6 C`. Alternate every 2 s. Fault screen when BMP280 is faulted.

---

## 5. Lab 9 recap — Drone Battery & Safety Monitor

### 5.1 Chain
`Analog voltage → ADC counts → filtered counts → engineering units → battery state → safety decision → system action`.
POT1 on RA0 simulates a 3S LiPo scaled to **0–12.6 V** (software scale only; the pin never sees 12.6 V). Five things to be able to prove: correct 10-bit value; ADC clock/acquisition chosen by calculation; sampling and warnings don't stop the system; noise and short dips don't cause false transitions; safe start and rule-based recovery.

### 5.2 ADC configuration (direct registers, no MCC/library)
- `ANSELA` bit = 1 for analog pins; `TRISA` bit = 1 input. `ADCON0`: `CHS<4:0>` channel (00000 = AN0, 00001 = AN1, 11111 = FVR), `GO/DONE`, `ADON`. `ADCON1`: `PVCFG` / `NVCFG` (VDD / VSS references). `ADCON2`: `ADFM = 1` (right-justified), `ACQT<2:0>`, `ADCS<2:0>`.
- `ADCS`: 000 = FOSC/2, 100 = FOSC/4, 001 = FOSC/8, 101 = FOSC/16, 010 = FOSC/32, 110 = FOSC/64. `ACQT`: 000 = 0, 001 = 2, 010 = 4, 011 = 6, 100 = 8, 101 = 12, 110 = 16, 111 = 20 TAD.
- **TAD must be ≥ 1 µs.** At 16 MHz: FOSC/16 = 1 µs, FOSC/32 = 2 µs, FOSC/64 = 4 µs. FOSC/2 (125 ns) is the deliberate "too fast" experiment.
- Acquisition model: `TACQ = TAMP + TC + TCOFF`, `TC = CHOLD (RIC + RSS + RS) ln(2047)`, with TAMP = 5 µs, CHOLD = 13.5 pF, RIC = 1 kΩ, RSS = 700 Ω, `TCOFF = (T − 25 °C) × 0.05 µs/°C`. For a 10 kΩ source at 50 °C this gives roughly 7.5 µs, so a chosen ACQT must cover that. Conversion = 11 TAD.
- ADC interrupt enable order: **clear ADIF → set ADIE → set PEIE → set GIE.**
- Keep source impedance ≤ 10 kΩ. High source impedance gives believable but wrong readings back-to-back; a 100 ms gap hides it because the hold capacitor tracks the input while idle. A capacitor at the pin fixes settling but costs bandwidth/response time. Lesson: a high-value battery divider needs a low source impedance or a buffer cap.

### 5.3 Derived constants (from the handout formulas; confirm against your notebook)

| Quantity | Value |
|---|---|
| ADC step at 3.300 V (÷1024) | ≈ 3.223 mV |
| One count in simulated battery volts (12.6 / 1023) | ≈ 12.32 mV |
| First count classified OK (V > 11.10 V) | **902** (matches the `ADC:0902` example) |
| First count not CRITICAL (V ≥ 10.50 V) | **853** |
| Largest sum of 16 samples | 16 368 → fits `uint16_t` |
| Samples a `uint16_t` can hold before overflow is possible | 64 |
| Largest `adc × 1260` | 1 288 980 → needs `uint32_t` |

### 5.4 Interrupt-driven sampling pipeline
- Timer ISR (1 ms): updates `ms_ticks`, starts a conversion if the ADC is idle.
- ADC ISR: clear ADIF, read the 10-bit result, update sum/min/max/count; after **16 samples** publish rounded average and peak-to-peak (PP) and set a data-ready flag.
- Main loop: with the ADC interrupt **briefly disabled**, copy shared 16-bit values to locals and clear the data-ready flag, then re-enable (PIC18 reads 16-bit values a byte at a time, so an ISR can tear them). All shared variables are `volatile`.
- When averaging is **off**, publish the newest raw sample instead of the average; block stats still run. A per-block counter lets you verify the sample rate (run 10 s, check count). LCD blocking (~2.2 ms) must not change the sample rate.

### 5.5 S1 user interface (RB4, debounced from the 1 ms tick, no long delay)
- **Short press:** toggle Flight view / Engineer view.
- **1 s hold:** toggle averaging on/off.
- D5–D2 LEDs show **bits 9:6 in Flight view**, **bits 3:0 in Engineer view**.
- Engineer view: `ADC:0902 AVG:ON` / `1110000110 PP:03`.

### 5.6 Battery supervisor (implement the transition rules exactly)

```c
battery_cV = (uint16_t)((((uint32_t)adc_value * 1260UL) + 511UL) / 1023UL);  // integer centivolts, rounded
#define BATTERY_LOW_CV           1110U   // 11.10 V
#define BATTERY_CRITICAL_CV      1050U   // 10.50 V
#define BATTERY_OK_RECOVER_CV    ????U   // YOUR value, justified from Part 3 noise data
#define BATTERY_CRIT_RECOVER_CV  ????U   // YOUR value, justified from Part 3 noise data
#define CRITICAL_CONFIRM_MS      1000U
#define CRITICAL_RECOVER_MS      2000U
#define USE_HYSTERESIS           1
```

```
Reset → BATTERY_CRITICAL ──(V ≥ CRIT_RECOVER for 2 s)──► BATTERY_LOW ──(V ≥ OK_RECOVER)──► BATTERY_OK
        BATTERY_CRITICAL ◄──(V < 10.50 V for 1 s)───────  BATTERY_LOW ◄──(V ≤ 11.10 V)───── BATTERY_OK
```
- **Starts in BATTERY_CRITICAL with `flight_enable = 0`** (unsafe until proven safe).
- Decide state from `battery_cV`, **not** raw counts. Restart a confirmation timer whenever its condition stops being true. Both recovery thresholds must be **higher** than the thresholds they recover from. With `USE_HYSTERESIS = 0`, recovery uses the entry thresholds (to demonstrate chatter).
- Keep the integer version (record flash use of integer vs float versions; the float comparison is done once in the Part 1 project because Lab 8 already links float code).

| State | LED (exactly one on) | Buzzer | `flight_enable` | LCD line 2 |
|---|---|---|---|---|
| BATTERY_OK | Green (RE0) | Off | 1 | `STATUS: OK` |
| BATTERY_LOW | Yellow (RE1) | Off | 1 | `STATUS: LOW` |
| BATTERY_CRITICAL | Red (RE2) | 200 ms on / 800 ms off | 0 | `CRITICAL!` |

- `flight_enable = 0` means **no permission to arm or continue normal flight**. It is **not** a command to cut power in the air.
- Battery page: `BAT: 12.20 V` / `STATUS: OK`, formatted with `snprintf(line, sizeof line, "BAT: %u.%02u V", battery_cV / 100, battery_cV % 100);`. Added to the Flight-view rotation so it alternates through **three pages** every 2 s.
- **In BATTERY_CRITICAL, stay on the battery page.** It **overrides the page rotation and the BMP280 fault screen.** LCD updates only from `lcdTask`; never `LCD_Clear()` in a periodic task.
- Buzzer pattern and both confirmation timers run from the 1 ms tick; no delays of your own.

### 5.7 Stretch ideas from Lab 9 (may or may not be required later)
- Self-test of VDD using the 1.024 V FVR on channel 31 before interrupts are enabled (VDD outside 3.0–3.6 V → `VDD FAULT`, remain CRITICAL). Return to AN0 before normal sampling.
- Paper design of a real 3S divider using the 2.048 V FVR reference (low source impedance, cap sizing, open-lower-resistor protection). If VDD is the reference and VDD sags, the reported battery voltage **rises** (dangerous: hides a low battery).
- Sensor-fault rejection: simulated voltage below 6.00 V → `SENSOR FAULT`, `flight_enable = 0`, clear only after 2 s valid.

### 5.8 Lab 9 verification checklist (15 tests, reuse as a regression suite)
1 Reset with POT at max → CRITICAL/`flight_enable=0` ≈ 2 s, then LOW, then OK. 2 Reset with POT at min → stays CRITICAL. 3 Drop below 11.10 V → yellow, LOW, buzzer off, enable = 1. 4 Rise just above 11.10 V but below recovery → stays LOW. 5 Above recovery → green/OK. 6 Dip below 10.50 V for < 1 s → stays LOW. 7 Below 10.50 V for > 1 s → red, `CRITICAL!`, buzzer, enable = 0. 8 Turn POT during CRITICAL → display updates, buzzer timing unchanged. 9 Rise above crit-recover for < 2 s then fall → stays CRITICAL. 10 Above crit-recover for > 2 s → LOW, buzzer off, enable = 1. 11 Hold near a threshold with hysteresis on → stable. 12 Exactly one status LED on in all states. 13 Flight view in OK → altitude, sensor, battery pages alternate every 2 s. 14 Disconnect BMP280 SDA → BMP fault shows, battery sensing/LEDs/buzzer/`flight_enable` keep working. 15 CRITICAL + BMP fault active → battery page stays.

---

## 6. Integrated system priorities (Lab 8 + Lab 9 together)

1. **Safety first:** `ProcessSafetyEvents()` and `BatterySupervisor()` run every loop pass in every system state.
2. **LCD arbitration (highest priority first):** battery CRITICAL page → BMP280 fault screen → calibration screen → rotating Flight view pages (altitude, sensor, battery) / Engineer view.
3. A sensor failure (BMP280 or otherwise) must **degrade gracefully**: show a fault, keep everything else running, retry on a timer, recover by rule.
4. Everything on the LCD is written from `lcdTask` only (250 ms).
5. No peripheral may starve another: ADC sampling continues during LCD writes, I²C, and SPI transactions.
6. Bus ownership: MSSP1 = SPI (IMU), MSSP2 = I²C (BMP280). An MSSP module cannot be both.

---

## 7. Engineering and coding rules (apply to every lab)

- **Staged development.** Build and verify in stages; do not move on until the current stage works. Debug in levels: power/wiring → bus transactions → sensor data → algorithm. Use the LCD as the debug display.
- **Direct register access** for peripherals; no MCC, no hiding libraries.
- **Timeouts on every hardware wait loop** (I²C, SPI, ADC `GO/DONE`). Return a status; never hang.
- **Validate before trusting:** verify device IDs, range-check data, reject impossible values.
- **Fail safe:** power-up state is unsafe/disabled until proven safe; recover only by explicit rule with confirmation timers.
- **Thresholds from data:** measure the noise, measure the signal, choose constants with a margin, and justify them in a comment with the measured numbers.
- **Hysteresis + confirmation time** for any threshold decision on noisy data.
- **Integer math where practical** in simple conversions (`uint32_t` casts to avoid 16-bit overflow on XC8); floats only where needed (BMP280).
- **Protect multi-byte shared data** (disable the writing interrupt while copying), and mark shared variables `volatile`.
- **Use named constants and enums**, not magic numbers. Document every design constant.
- Don't modify `lcd.c` / `lcd.h`. If a bug is suspected, email the instructor.

### Common pitfalls (from Labs 8 and 9)
| Symptom | Likely cause |
|---|---|
| LCD row of blocks / nothing | RS/E/D4–D7 wiring, `_XTAL_FREQ` lower than real clock, contrast pot, R/W not grounded |
| LCD works then stops after adding peripheral code | A whole-byte write to `TRISD`/`ANSELD` undid `LCD_Init()` |
| Build error from `lcd.c` about `_XTAL_FREQ` | Macro not defined project-wide |
| LCD flicker / leftover characters | `LCD_Clear()` in a periodic task / using `LCD_Print` instead of `LCD_PrintLine` |
| I²C ID = 0xFF / timeout | Wiring, missing pull-ups, wrong address, PORTD left analog |
| Pressure wildly wrong | Missing `(uint32_t)` casts, wrong endianness, compensating pressure before temperature |
| Altitude sign reversed | `P` and `Pref` swapped |
| Altitude ≈ 0 forever | Pref updated after calibration |
| Board won't program | LVP off, or a second PIC in the 28-pin socket |
| Digital input always reads 0 | ANSEL bit still set |
| ADC reading plausible but wrong | TAD < 1 µs, acquisition too short for source impedance |
| State chatters | No hysteresis, or thresholds below measured noise |
| Reported ADC count torn/garbled | 16-bit shared value copied without disabling the interrupt |
| System freezes when a wire is pulled | Wait loop without a timeout |

---

## 8. Evaluation style (what to expect for Lab 10 as well)

- Graded mainly on a **working demonstration** and the ability to **explain the system** (checkoffs).
- Code must include **explanatory comments** on each major subsystem and on **why** each chosen threshold/α/timing was chosen, with the measured values.
- Deliverables have typically been: complete MPLAB X/XC8 project (with unmodified `lcd.c`/`lcd.h`), completed tables, justified thresholds with data, a photo of the circuit, and sometimes a short demo video.
- Handouts usually include a **pre-lab calculation table**, staged parts with checkoffs, an **experiment where something is broken on purpose** to see the failure, and a **verification table** to run before final checkoff.

---

## 9. Standing project defaults (use these unless the Lab 10 handout changes them)

```c
// Clock / project
#define _XTAL_FREQ 16000000          // project-wide macro, not in main.c
// Config: FOSC = INTIO67, LVP = ON, 16 MHz internal oscillator

// Bus
#define BMP280_ADDR7   0x76
#define BMP280_WRITE   ((BMP280_ADDR7 << 1) | 0)   // 0xEC
#define BMP280_READ    ((BMP280_ADDR7 << 1) | 1)   // 0xED
#define BMP280_CHIP_ID 0x58
#define I2C_TIMEOUT_COUNT 10000u

// Scheduler (ms)
#define SENSOR_PERIOD_MS 50u
#define STATE_PERIOD_MS  100u
#define LCD_PERIOD_MS    250u
#define PAGE_PERIOD_MS   2000u        // = 8 LCD updates

// Battery
#define BATTERY_LOW_CV      1110U
#define BATTERY_CRITICAL_CV 1050U
#define CRITICAL_CONFIRM_MS 1000U
#define CRITICAL_RECOVER_MS 2000U
```

---

## 10. Hardware checklist before powering up any lab build

- [ ] J45 on 3V3; TVDD ≈ 3.3 V with nothing else connected
- [ ] PIC18F46K22 in the 40-pin socket; 28-pin socket and both mikroBUS sockets empty
- [ ] BMP280 VCC on a 3V3 pin; I²C pull-ups to 3.3 V present (check with power off)
- [ ] LCD VDD on 5V (or 3V3 if rated), **R/W to GND**, contrast pot wired
- [ ] Any external analog input powered from **3V3 only**, never 5V
- [ ] Buzzer is 3.3 V compatible (or driven through a transistor); LEDs have 330 Ω resistors
- [ ] Common ground across everything
- [ ] Nothing connected to RB5, RB6, RB7, RE3; S2 not pressed

---

## 11. LAB 10 — HANDOUT SPECIFICS (fill in)

> The Lab 8 handout previewed Lab 9 (ADC battery monitoring). The Lab 9 handout does not describe Lab 10, so this section is a template to complete from the Lab 10 handout.

**Title / theme:** _______________________________________

**New peripheral(s) or concept(s):** _______________________________________

**New pins and hardware (check against the Section 2 pin map for conflicts):**

| Signal | PIC pin | Hardware | Conflict check |
|---|---|---|---|
| | | | |

**New required behavior:**
1.
2.
3.

**New timing / task rates (added to the Section 3.2 table):**

**New states or modes, and how they rank in the LCD arbitration order (Section 6):**

**Pre-lab calculations required:**

**Parts, checkoffs, and the "break it on purpose" experiments:**

**Verification table additions (new tests to append to the Lab 9 regression list):**

**Submission items:**

**What stays the same from Labs 8 and 9 (default: everything in Sections 2–9):**

**What the handout changes or overrides:**

---

## 12. Values only your own project supplies (fill in from your Lab 8 / Lab 9 work)

| Item | Your value | Where it came from |
|---|---|---|
| Timer used for the 1 ms tick | | Lab 8 |
| ICM-20948 chip-select pin | | Lab 7/8 |
| Filter α | | Lab 8 Stage 9 experiments |
| Stationary Δh min / max | | Lab 8 Section 28 (30 s on bench) |
| Motion Δh peak | | Lab 8 Section 28 |
| `CLIMB_ENTER_M` / `CLIMB_EXIT_M` | | Lab 8 |
| `DESCEND_ENTER_M` / `DESCEND_EXIT_M` | | Lab 8 |
| `GROUND_BAND_M` | | Lab 8 |
| `CAL_MAX_SPREAD_PA` | | Lab 8 |
| ADC clock (ADCS) and its TAD | | Lab 9 pre-lab |
| ACQT setting and time | | Lab 9 pre-lab |
| Measured VDD at TVDD | | Lab 9 Part 1 |
| Typical PP (averaging off / on) | | Lab 9 Part 3 |
| `BATTERY_OK_RECOVER_CV` | | Lab 9 Part 4, justified by PP data |
| `BATTERY_CRIT_RECOVER_CV` | | Lab 9 Part 4, justified by PP data |
| Flash used: integer vs float scaling | | Lab 9 Part 4 |
| Any pin moved to resolve a conflict | | Source comment |

---

## 13. How to use this file when working on Lab 10

1. Read Sections 2–7 as the standing rules. They apply unless the Lab 10 handout says otherwise.
2. Fill in Section 11 from the Lab 10 handout and Section 12 from your own results.
3. Check every new pin against the Section 2 pin map before wiring.
4. Add any new task to the Section 3.2 rate table, and decide where any new display or fault message ranks in the Section 6 arbitration order.
5. Build in stages, run the Lab 9 regression checklist (5.8) after integrating, and comment every design constant with the data that justifies it.
