#include "lab.h"
#include "config.h"
#include "LCD.h"
#include <stddef.h>

volatile uint8_t state = DISARMED, faults, encoder_b, remote_pending;
volatile uint16_t frame_width = 1500, applied, edge_total, capture_time;
static volatile uint16_t servo_request = 1500;
static volatile uint32_t ticks;
static volatile uint16_t timer1_wraps;
static volatile uint8_t estop_edge;
bool rpm_mode, link_ok, rpm_valid;
uint8_t page;
uint16_t rpm, target;
uint32_t job_max[JOBS], gap_window, gap_max;
static uint32_t last_h;
static bool seen_h;
static uint16_t request;
static bool encoder_lost;

uint16_t timer_us(void)
{
    uint8_t low = TMR1L;  /* RD16 latches the high byte on this read. */
    return (uint16_t)TMR1H << 8 | low;
}

static uint32_t extended_us(void)
{
    uint8_t enabled = INTCONbits.GIEL;
    INTCONbits.GIEL = 0;
    uint16_t high = timer1_wraps;
    uint16_t first = timer_us();
    uint16_t low = timer_us();
    /* At a byte carry take a sample wholly on the new side of the carry. */
    if ((first ^ low) & 0xff00u) low = timer_us();
    if (PIR1bits.TMR1IF) {
        ++high;
        low = timer_us();
    }
    INTCONbits.GIEL = enabled;
    return (uint32_t)high << 16 | low;
}

uint32_t milliseconds(void)
{
    uint8_t enabled = INTCONbits.GIEL;
    INTCONbits.GIEL = 0;
    uint32_t now = ticks;
    INTCONbits.GIEL = enabled;
    return now;
}

#if LAB_STAGE >= 2 && START_DUTY_X10 && MAX_EDGE_SPACING_MS
static uint16_t edges_now(void)
{
    uint8_t enabled = INTCONbits.GIEH;
    INTCONbits.GIEH = 0;
    uint16_t value = edge_total;
    INTCONbits.GIEH = enabled;
    return value;
}

#endif

#if LAB_STAGE >= 2
static void servo_interval(uint16_t us)
{
    uint16_t reload = (uint16_t)(0u - us);
    TMR3H = (uint8_t)(reload >> 8);
    TMR3L = (uint8_t)reload;
}

#endif

void __interrupt(high_priority) high_isr(void)
{
    if (INTCON3bits.INT1IE && INTCON3bits.INT1IF) {
        CCP1CON = 0;
        LATCbits.LATC2 = 0;
        faults |= ESTOP;  /* The nonzero latch is also the sticky drive inhibit. */
        applied = 0;
        estop_edge = 1;
        INTCON3bits.INT1IF = 0;
    }
#if LAB_STAGE >= 2
    if (PIE2bits.TMR3IE && PIR2bits.TMR3IF) {
        if (LATCbits.LATC0) {
            LATCbits.LATC0 = 0;
            servo_interval(20000u - frame_width);
        } else {
            frame_width = state == ARMED && !faults && !remote_pending &&
                          PORTBbits.RB1 ? servo_request : 1500;
            LATCbits.LATC0 = 1;
            servo_interval(frame_width);
        }
        PIR2bits.TMR3IF = 0;
    }
    if (PIE2bits.CCP2IE && PIR2bits.CCP2IF) {
        PIR2bits.CCP2IF = 0;
        uint8_t low = CCPR2L;
        capture_time = (uint16_t)CCPR2H << 8 | low;
        ++edge_total;
        encoder_b = PORTBbits.RB4;
    }
#endif
}

void __interrupt(low_priority) low_isr(void)
{
    if (INTCONbits.TMR0IE && INTCONbits.TMR0IF) {
#if SCOPE_TICK
        LATEbits.LATE2 = 1;
#endif
        TMR0L = 6;
        INTCONbits.TMR0IF = 0;
        ++ticks;
#if SCOPE_TICK
        LATEbits.LATE2 = 0;
#endif
    }
    if (PIE1bits.TMR1IE && PIR1bits.TMR1IF) {
        PIR1bits.TMR1IF = 0;
        ++timer1_wraps;
    }
    if (PIE1bits.RC1IE && PIR1bits.RC1IF) serial_rx_isr();
    if (PIE1bits.TX1IE && PIR1bits.TX1IF) serial_tx_isr();
}

void latch(uint8_t bits)
{
    uint8_t enabled = INTCONbits.GIEH;
    INTCONbits.GIEH = 0;
    CCP1CON = 0;
    LATCbits.LATC2 = 0;
    faults |= bits;
    applied = 0;
    INTCONbits.GIEH = enabled;
}

void heartbeat(uint32_t now)
{
    seen_h = true;
    last_h = now;
}

static uint8_t chirp_count;
static enum { QUIET, SOUND, SILENCE } buzzer_state;
static uint32_t chirp_due;

void chirps(uint8_t count)
{
    if (chirp_count < 250) chirp_count += count;
}

static void buzzer(uint32_t now)
{
    if (buzzer_state != QUIET && (int32_t)(now - chirp_due) < 0) return;
    if (buzzer_state == SOUND) {
        LATEbits.LATE0 = !BUZZER_ACTIVE_HIGH;
        buzzer_state = SILENCE;
        chirp_due = now + 75;
        return;
    }
    buzzer_state = QUIET;
    if (chirp_count) {
        --chirp_count;
        LATEbits.LATE0 = BUZZER_ACTIVE_HIGH;
        buzzer_state = SOUND;
        chirp_due = now + 75;
    }
}

typedef struct {
    bool candidate, down, known;
    uint32_t changed;
} Button;
enum { ARM_KEY, STOP_KEY, MODE_KEY, ACK_KEY };
enum { NO_EVENT, PRESS, RELEASE };
static Button buttons[4];

static uint8_t debounce(Button *b, bool down, uint32_t now)
{
    if (down != b->candidate) {
        b->candidate = down;
        b->changed = now;
    }
    if (now - b->changed < 20 || (b->known && b->down == down)) return NO_EVENT;
    bool known = b->known;
    b->known = true;
    b->down = down;
    /* An initially held button cannot generate a press. */
    return down ? (known ? PRESS : NO_EVENT) : RELEASE;
}

static bool released(uint8_t key)
{
    const Button *b = &buttons[key];
    return b->known && !b->candidate && !b->down;
}

static const struct {uint16_t rpm, duty;} curve[] = MOTOR_CURVE;
#define POINTS (sizeof curve / sizeof curve[0])
static bool curve_ready;
static bool valid_curve(void)
{
#if LAB_STAGE < 2 || !EDGES_IN_TEN_TURNS || !START_DUTY_X10 || !MAX_EDGE_SPACING_MS
    return false;
#else
    if (POINTS < 6) return false;
    if (curve[0].rpm || curve[0].duty) return false;
    for (unsigned i = 1; i < POINTS; ++i) {
        if (curve[i].rpm <= curve[i-1].rpm || curve[i].duty <= curve[i-1].duty ||
            curve[i].duty > DUTY_CAP_X10) return false;
    }
    return true;
#endif
}

static uint16_t closed_loop(void)
{
    unsigned i = 1;
    while (i + 1 < POINTS && target > curve[i].rpm) ++i;
    int32_t span = (int32_t)curve[i].rpm - curve[i-1].rpm;
    int32_t rise = (int32_t)curve[i].duty - curve[i-1].duty;
    int32_t ff = curve[i-1].duty + ((int32_t)target - curve[i-1].rpm)*rise/span;
    int32_t command = ff + ((int32_t)target - rpm) * KP_X1000 / 100;
    if (command <= 0) return 0;
    if (command > DUTY_CAP_X10) return DUTY_CAP_X10;
    return (uint16_t)command;
}

static void speed_job(void)
{
    static uint16_t previous;
    static uint32_t last;
    uint8_t lo = INTCONbits.GIEL, hi = INTCONbits.GIEH;
    INTCONbits.GIEL = 0;
    INTCONbits.GIEH = 0;
    uint16_t edges = edge_total;
    uint32_t time = ticks;
    INTCONbits.GIEH = hi;
    INTCONbits.GIEL = lo;
    uint32_t elapsed = time - last;
    uint16_t delta = (uint16_t)(edges - previous);
    last = time;
    previous = edges;
#if LAB_STAGE >= 2 && EDGES_IN_TEN_TURNS > 0
    if (elapsed) {
        /* The numerator can exceed 32 bits for high-CPR encoders. */
        uint64_t value = (uint64_t)delta * 600000UL / ((uint64_t)EDGES_IN_TEN_TURNS * elapsed);
        rpm = value > UINT16_MAX ? UINT16_MAX : (uint16_t)value;
        rpm_valid = true;
    }
#else
    (void)delta;
    (void)elapsed;
#endif
    if (state == ARMED && !faults && rpm_mode && curve_ready && rpm_valid &&
        throttle.valid && throttle.pct >= 5) {
        target = (uint16_t)((uint32_t)throttle.pct * curve[POINTS-1].rpm / 100);
        request = closed_loop();
    }
}

static void encoder_guard(uint32_t now)
{
#if LAB_STAGE >= 2 && START_DUTY_X10 && MAX_EDGE_SPACING_MS
    static uint16_t loss_edge;
    static uint32_t crossing, last_edge;
    static uint16_t previous;
    static bool watching;
    uint16_t edges = edges_now();
    if (encoder_lost && edges != loss_edge) encoder_lost = false;
    uint8_t hi = INTCONbits.GIEH;
    INTCONbits.GIEH = 0;
    uint16_t duty = applied;
    INTCONbits.GIEH = hi;
    if (state != ARMED || faults || duty < START_DUTY_X10) {
        watching = false;
        return;
    }
    if (!watching) {
        crossing = last_edge = now;
        previous = edges;
        watching = true;
    }
    if (previous != edges) {
        previous = edges;
        last_edge = now;
    }
    if (now - crossing >= START_GRACE_MS && now - last_edge > 3UL*MAX_EDGE_SPACING_MS) {
        loss_edge = edges;
        encoder_lost = true;
        latch(ENCODER);
    }
#else
    (void)now;
#endif
}

static const char *arm_block(uint32_t now)
{
    if (!released(STOP_KEY) || (faults & ESTOP)) return "ESTOP";
    if (!battery.valid) return "BATTERY_ADC";
    if (battery_level == 'C' || (faults & BATTERY)) return "BATTERY_CRITICAL";
    if (!imu_fresh(now) || (faults & IMU)) return "IMU";
    if (!baro_fresh(now) || (faults & BARO)) return "BARO";
    if (!link_ok || (faults & LINK)) return "HEARTBEAT";
    if (!throttle.valid || throttle.pct >= 5) return "THROTTLE";
    if (!baseline_ready) return "BASELINE";
    if (faults & ENCODER) return "ENCODER";
    if (faults) return "REMOTE_STOP";
#if LAB_STAGE >= 2
    if (rpm_mode && !curve_ready) return "RPM_CAL";
#endif
    return NULL;
}

static void commit(bool permitted)
{
    bool drive = permitted && throttle.pct >= 5;
    if (!drive) request = target = 0;
    else if (!rpm_mode) {
        target = 0;
        request = (uint16_t)((uint32_t)throttle.pct * DUTY_CAP_X10 / 100);
    }
    uint16_t width = permitted ? 1000u + 10u*throttle.pct : 1500u;
    if (width < SERVO_MIN_US) width = SERVO_MIN_US;
    if (width > SERVO_MAX_US) width = SERVO_MAX_US;
#if LAB_STAGE >= 2
    uint16_t counts = (uint16_t)(((uint32_t)request*800 + 500)/1000);
    const uint16_t cap = (uint16_t)((uint32_t)DUTY_CAP_X10*800/1000);
    if (counts > cap) counts = cap;
    uint16_t actual = (uint16_t)(((uint32_t)counts*1000 + 400)/800);
    drive = drive && counts != 0;
#endif
    uint8_t hi = INTCONbits.GIEH;
    INTCONbits.GIEH = 0;
    bool armed = state == ARMED && !faults && !remote_pending &&
                 PORTBbits.RB1 && !INTCON3bits.INT1IF;
    servo_request = armed ? width : 1500;
#if LAB_STAGE == 1
    frame_width = servo_request; /* Only a virtual servo command in A. */
#endif
    if (armed && drive) {
#if LAB_STAGE == 1
        LATCbits.LATC2 = 1;
        applied = 1000;
#else
        CCPR1L = (uint8_t)(counts >> 2);
        CCP1CON = (uint8_t)(0x0c | ((counts & 3) << 4));
        applied = actual;
#endif
    } else {
        CCP1CON = 0;
        LATCbits.LATC2 = 0;
        applied = 0;
    }
    INTCONbits.GIEH = hi;
}

static void safety(uint32_t now)
{
    static bool arm_released, mode_held, mode_consumed;
    static uint32_t mode_since;
    uint8_t events[4], pins = PORTB;
    bool was_fault = state == FAULT;
    uint8_t hi = INTCONbits.GIEH;
    INTCONbits.GIEH = 0;
    bool edge = estop_edge;
    estop_edge = 0;
    INTCONbits.GIEH = hi;
    if (edge) {
        buttons[STOP_KEY].known = false;
        buttons[STOP_KEY].changed = now;
    }
    for (uint8_t i = 0; i < 4; ++i)
        events[i] = debounce(&buttons[i], !(pins & (1u << i)), now);
    if (released(ARM_KEY)) arm_released = true;
    if (!(pins & 2)) latch(ESTOP);
    link_ok = seen_h && now - last_h <= 1000;
    if (!link_ok) seen_h = false;
    if (!link_ok && state == ARMED) latch(LINK);
    if (bad_imu_id || now - imu_time > 100) latch(IMU);
    if (now - baro_time > 500) latch(BARO);
    if (faults) state = FAULT;

    if (events[MODE_KEY] == PRESS) {
        mode_held = true;
        mode_consumed = false;
        mode_since = now;
    }
    if (mode_held && !mode_consumed && now - mode_since >= 1000) {
        mode_consumed = true;
        if (state == DISARMED) rpm_mode = !rpm_mode;
    }
    if (events[MODE_KEY] == RELEASE && mode_held) {
        if (!mode_consumed) page = (page + 1u) & 3u;
        mode_held = false;
    }
    if (events[ARM_KEY] == PRESS && arm_released) {
        arm_released = false;
        if (state == ARMED) state = DISARMED;
        else {
            const char *reason = arm_block(now);
            if (reason) { refused(reason); chirps(2); }
            else state = ARMED;
        }
    }
    if (was_fault && events[ACK_KEY] == PRESS && !edge &&
        released(ARM_KEY) && released(STOP_KEY) && throttle.valid && throttle.pct < 5 &&
        battery.valid && battery_level != 'C' && (!(faults & BATTERY) || battery.pct > 25) &&
        imu_fresh(now) && baro_fresh(now) &&
        (!(faults & LINK) || link_ok) && !encoder_lost) {
        uint8_t lo = INTCONbits.GIEL;
        INTCONbits.GIEL = 0;
        INTCONbits.GIEH = 0;
        if ((PORTB & 3) == 3 && !INTCON3bits.INT1IF && !estop_edge &&
            !remote_pending && !PIR1bits.RC1IF) {
            faults = 0;
            state = DISARMED;
            arm_released = false;
            buttons[ARM_KEY].known = false;
            buttons[ARM_KEY].changed = now;
        }
        INTCONbits.GIEH = hi;
        INTCONbits.GIEL = lo;
    }
    commit(state == ARMED && !faults && throttle.valid && battery.valid &&
           link_ok && imu_fresh(now) && baro_fresh(now));
    encoder_guard(now);
    if (faults) {
        state = FAULT;
        request = target = 0;
    }
    LATAbits.LATA2 = faults != 0;
    LATAbits.LATA3 = battery_level == 'L';
    LATAbits.LATA6 = rpm_mode;
    LATAbits.LATA7 = link_ok;
    LATEbits.LATE1 = state == ARMED;
    buzzer(now);
}

static const char *reset_name(uint8_t r)
{
    if (!(r & 0x02)) return "POR";
    if (!(r & 0x01)) return "BOR";
    if (!(r & 0x08)) return "WDT";
    if (!(r & 0x10)) return "RESET";
    return "MCLR";
}

static void board_init(void)
{
    OSCCONbits.IRCF = 7;
    OSCCONbits.SCS = 2;
    OSCTUNEbits.PLLEN = 0;
    CCP1CON = 0;
    LATA &= 0x03; LATBbits.LATB5 = 1;
    LATC &= 0x12; LATCbits.LATC3 = 1; LATCbits.LATC6 = 1;
    LATD &= 0x03;
    LATE = BUZZER_ACTIVE_HIGH ? 0 : 1;
    ANSELA = 3; ANSELB = 0; ANSELC = 0;
    ANSELD &= 0x03;  /* LCD */
    ANSELD &= (uint8_t)~0x03;  /* I2C2 */
    ANSELE = 0;
    TRISA = 3; TRISB = 0xdf;
    TRISC = 0x92;  /* RC7 RX, RC4 SDI, RC1 capture */
    TRISD |= 3; TRISE &= 0xf8;
    sensors_init();
    LCD_init();
}

static void timers_init(void)
{
    RCONbits.IPEN = 1;
    INTCON2bits.INTEDG1 = 0;
    INTCON3bits.INT1IP = 1;
    INTCON3bits.INT1IF = 0;
    INTCON3bits.INT1IE = 1;
    INTCON2bits.TMR0IP = 0;
    T0CON = 0x43;
    TMR0L = 6;
    INTCONbits.TMR0IF = 0;
    INTCONbits.TMR0IE = 1;
    T1CON = 0x22;
    TMR1H = 0; TMR1L = 0;
    IPR1bits.TMR1IP = 0;
    PIR1bits.TMR1IF = 0;
    PIE1bits.TMR1IE = 1;
#if LAB_STAGE >= 2
    CCPTMRS0bits.C1TSEL = 0;
    CCPTMRS0bits.C2TSEL = 0;
    PR2 = 199; CCPR1L = 0; T2CON = 4;
    T3CON = 0x22;
    servo_interval(1500);
    IPR2bits.TMR3IP = 1;
    PIR2bits.TMR3IF = 0;
    PIE2bits.TMR3IE = 1;
    CCP2CON = 5;
    IPR2bits.CCP2IP = 1;
    PIR2bits.CCP2IF = 0;
    PIE2bits.CCP2IE = 1;
    T3CONbits.TMR3ON = 1;
#endif
    uint8_t pins = PORTB;
    for (uint8_t i = 0; i < 4; ++i) buttons[i].candidate = !(pins & (1u << i));
    T1CONbits.TMR1ON = 1;
    T0CONbits.TMR0ON = 1;
}

static bool due(uint32_t now, uint32_t *deadline, uint16_t period)
{
    if ((int32_t)(now - *deadline) < 0) return false;
    *deadline += period;
    if ((int32_t)(now - *deadline) >= 0)
        *deadline += ((now - *deadline)/period + 1)*period;
    return true;
}

void main(void)
{
    uint8_t reset = RCON;
    INTCON = 0;
    WDTCONbits.SWDTEN = 0;
    RCON |= 0x1f;
    board_init();
    curve_ready = valid_curve();
    serial_init();
    boot_lines(reset_name(reset));
    timers_init();
    INTCONbits.GIEL = 1;
    INTCONbits.GIEH = 1;
#if LAB_STAGE == 3
    WDTCONbits.SWDTEN = 1;
#endif
    static const uint8_t periods[JOBS] = {5,10,20,200,100,100,125};
    static uint32_t next[JOBS] = {5,1,2,200,3,100,9};
    uint32_t previous = 0, blink = 500;
    for (;;) {
        bool safety_ran = false;
        uint32_t now = milliseconds();
        if (due(now, &next[SAFETY_JOB], 5)) {
            LATAbits.LATA4 = 1;
            uint32_t start = extended_us();
            uint32_t gap = start - previous;
            previous = start;
            if (gap > gap_window) gap_window = gap;
            if (gap > gap_max) gap_max = gap;
            safety(now);
            LATAbits.LATA4 = 0;
            uint32_t elapsed = extended_us() - start;
            if (elapsed > job_max[SAFETY_JOB]) job_max[SAFETY_JOB] = elapsed;
            safety_ran = true;
        }
        commands(now);
        if (due(now, &blink, 500)) LATAbits.LATA5 ^= 1;
        uint8_t job;
        for (job = ADC_JOB; job < JOBS; ++job) {
            if (!due(now, &next[job], periods[job])) continue;
            uint32_t start = extended_us();
            switch (job) {
            case ADC_JOB: sample_adc(now); break;
            case IMU_JOB: sample_imu(now); break;
            case SPEED_JOB: speed_job(); break;
            case BARO_JOB: sample_baro(now); break;
            case UART_JOB: telemetry(now); break;
            case LCD_JOB: lcd_row(now); break;
            }
            uint32_t elapsed = extended_us() - start;
            if (elapsed > job_max[job]) job_max[job] = elapsed;
            break;
        }
        if (job == JOBS) service_reports();
#if LAB_STAGE == 3
        if (safety_ran) CLRWDT();
#else
        (void)safety_ran;
#endif
    }
}
