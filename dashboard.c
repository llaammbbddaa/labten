#include "lab.h"
#include "LCD.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

static const char header[] =
    "t_ms,state,mode,faults,thr,batt,blvl,p_pa,alt_cm,ax,ay,az,servo_us,duty_x10,rpm_tgt,rpm,drops,gap_us\n";
static char tx[256], line[180];
static volatile uint8_t tx_head, tx_tail;
static volatile char rx[16];
static volatile uint8_t rx_head, rx_tail;
static uint32_t drops;

void serial_init(void)
{
    BAUDCON1bits.BRG16 = 1;
    TXSTA1 = 0x24;
    SPBRGH1 = 0;
    SPBRG1 = 34;
    RCSTA1 = 0x90;
    IPR1bits.RC1IP = 0;
    IPR1bits.TX1IP = 0;
    PIE1bits.RC1IE = 1;
    PIE1bits.TX1IE = 0;
}

void serial_rx_isr(void)
{
    if (RCSTA1bits.OERR) {
        RCSTA1bits.CREN = 0;
        for (uint8_t i = 0; i < 2 && PIR1bits.RC1IF; ++i) (void)RCREG1;
        RCSTA1bits.CREN = 1;
        return;
    }
    bool bad = RCSTA1bits.FERR;
    char c = RCREG1;
    if (bad) return;
    if (c == 'X') { remote_pending = 1; return; } /* Independent of FIFO space. */
    uint8_t next = (rx_head + 1u) & 15u;
    if (next != rx_tail) {
        rx[rx_head] = c;
        rx_head = next;
    }
}

void serial_tx_isr(void)
{
    if (tx_tail != tx_head) TXREG1 = (uint8_t)tx[tx_tail++];
    if (tx_tail == tx_head) PIE1bits.TX1IE = 0;
}

static bool enqueue(const char *data, int length)
{
    if (length <= 0 || length > (uint8_t)(tx_tail - tx_head - 1u)) return false;
    uint8_t head = tx_head;
    while (length-- > 0) tx[head++] = *data++;
    uint8_t lo = INTCONbits.GIEL;
    INTCONbits.GIEL = 0;
    tx_head = head;
    PIE1bits.TX1IE = 1;
    INTCONbits.GIEL = lo;
    return true;
}

static bool send_formatted(int n)
{
    return n > 0 && (unsigned)n < sizeof line && enqueue(line, n);
}

void boot_lines(const char *cause)
{
    /* Empty 255-byte queue at boot fits both complete records. */
    send_formatted(snprintf(line, sizeof line, "#RESET,%s\n", cause));
    enqueue(header, sizeof header - 1);
}

static const char *mode_name(void) { return rpm_mode ? "RPM" : "DUTY"; }
static char state_name(void) { return faults ? 'F' : state == ARMED ? 'A' : 'D'; }

typedef enum { REFUSAL, STATUS_REPORT, TIMING, CAPTURE } Report;
static struct { Report kind; const char *reason; } reports[12];
static uint8_t report_head, report_tail, report_count;

static void report(Report kind, const char *reason)
{
    if (report_count == 12) return;
    reports[report_head].kind = kind;
    reports[report_head].reason = reason;
    if (++report_head == 12) report_head = 0;
    ++report_count;
}

void refused(const char *reason) { report(REFUSAL, reason); }

/* Build numeric records directly. Decimal place subtraction has bounded cost
 * on an 8-bit core and avoids a printf conversion for every field. */
static uint8_t used;
static void put_char(char c)
{
    if (used < sizeof line) line[used++] = c;
}

static void put_text(const char *s)
{
    while (*s) put_char(*s++);
}

static void put_number(uint32_t value)
{
    static const uint32_t place[] = {
        1000000000UL,100000000UL,10000000UL,1000000UL,100000UL,
        10000UL,1000UL,100UL,10UL,1UL
    };
    bool started = false;
    for (uint8_t i = 0; i < 10; ++i) {
        uint32_t unit = place[i];
        uint8_t digit = 0;
        while (value >= unit) {
            value -= unit;
            ++digit;
        }
        if (digit || started || i == 9) {
            put_char((char)('0' + digit));
            started = true;
        }
    }
}

static void csv_unsigned(uint32_t value)
{
    put_char(',');
    put_number(value);
}

static void csv_sample(bool valid, int32_t value)
{
    put_char(',');
    if (!valid) put_text("---");
    else {
        if (value < 0) put_char('-');
        uint32_t magnitude = (uint32_t)value;
        put_number(value < 0 ? 0UL - magnitude : magnitude);
    }
}

static bool finish_record(void)
{
    if (used == sizeof line) return false;
    put_char('\n');
    return enqueue(line, used);
}

void service_reports(void)
{
    if (!report_count) return;
    /* Wait for ample space before formatting a pending report. */
    if ((uint8_t)(tx_tail - tx_head - 1u) < sizeof line) return;
    bool sent;
    switch (reports[report_tail].kind) {
    case REFUSAL:
        sent = send_formatted(snprintf(line, sizeof line, "#ARM_REFUSED,%s\n", reports[report_tail].reason));
        break;
    case STATUS_REPORT:
        sent = send_formatted(snprintf(line, sizeof line, "#STATUS,%c,%02X,%s,lab10-1,stage=%u\n",
                     state_name(), (unsigned)faults, mode_name(), LAB_STAGE));
        break;
    case TIMING: {
        static const char *const labels[JOBS] = {
            ",safety=", ",adc=", ",imu=", ",speed=", ",baro=", ",uart=", ",lcd="
        };
        used = 0;
        put_text("#TIMING,gap_us=");
        put_number(gap_max);
        for (uint8_t i = 0; i < JOBS; ++i) {
            put_text(labels[i]);
            put_number(job_max[i]);
        }
        sent = finish_record();
        break;
    }
    default: {
        uint8_t hi = INTCONbits.GIEH;
        INTCONbits.GIEH = 0;
        uint16_t edges = edge_total, stamp = capture_time;
        uint8_t b = encoder_b;
        INTCONbits.GIEH = hi;
        sent = send_formatted(snprintf(line, sizeof line, "#ENC,edges=%u,B=%u,capture_us=%u\n",
                     edges, (unsigned)b, stamp));
        break;
    }
    }
    if (sent) {
        if (++report_tail == 12) report_tail = 0;
        --report_count;
    }
}

void commands(uint32_t now)
{
    if (remote_pending) {
        /* Leave the inhibit asserted until the sticky fault takes over. */
        latch(REMOTE);
        remote_pending = 0;
    }
    for (uint8_t i = 0; i < 4 && rx_tail != rx_head; ++i) {
        char c = rx[rx_tail];
        rx_tail = (rx_tail + 1u) & 15u;
        switch (c) {
        case 'H': heartbeat(now); break;
        case 'Z': if (state == DISARMED && !faults) reset_baseline(); break;
        case '?':
            if (report_count <= 8) {
                report(STATUS_REPORT, NULL); report(TIMING, NULL); report(CAPTURE, NULL);
            }
            break;
#if LAB_STAGE == 3
        case 'W': for (;;) { NOP(); } /* Deliberate foreground hang for D15. */
#endif
        }
    }
}

void alt_line(uint32_t now)
{
    used = 0;
    put_text("#ALT");
    csv_unsigned(now);
    csv_sample(true, raw_altitude);
    csv_sample(true, altitude);
    if (!finish_record()) ++drops;
}

/* All signed sensor values (including raw altitude) fit in eleven digits plus NUL. */
static void field(char dest[12], bool valid, int32_t value, const char *missing)
{
    if (valid) snprintf(dest, 12, "%ld", value);
    else strcpy(dest, missing);
}

static void outputs(uint16_t *width, uint16_t *duty)
{
    uint8_t hi = INTCONbits.GIEH;
    INTCONbits.GIEH = 0;
    *width = frame_width;
    *duty = applied;
    INTCONbits.GIEH = hi;
}

void telemetry(uint32_t now)
{
    static const char hex[] = "0123456789ABCDEF";
    uint16_t width, duty;
    uint8_t hi = INTCONbits.GIEH;
    INTCONbits.GIEH = 0;
    uint8_t mask = faults;
    char state_code = state_name();
    width = frame_width;
    duty = applied;
    INTCONbits.GIEH = hi;

    used = 0;
    put_number(now);
    put_char(','); put_char(state_code);
    put_char(','); put_text(mode_name());
    put_char(','); put_char(hex[mask >> 4]); put_char(hex[mask & 15]);
    csv_sample(throttle.valid, throttle.pct);
    csv_sample(battery.valid, battery.pct);
    put_char(',');
    if (battery.valid) put_char((char)battery_level);
    else put_text("---");
    bool baro = baro_fresh(now), imu = imu_fresh(now);
    csv_sample(baro, (int32_t)pressure);
    csv_sample(baro && baseline_ready, altitude);
    for (uint8_t i = 0; i < 3; ++i) csv_sample(imu, xyz[i]);
    csv_unsigned(width);
    csv_unsigned(duty);
    csv_unsigned(target);
    csv_sample(rpm_valid, rpm);
    csv_unsigned(drops);
    csv_unsigned(gap_window);
    if (finish_record()) gap_window = 0;
    else ++drops;
}

static void WriteLCDLine(uint8_t row, const char *text)
{
    char padded[17];
    snprintf(padded, sizeof padded, "%-16.16s", text);
    LCD_cursor_set(row, 1);
    LCD_write_string(padded);
}

static const char *fault_name(void)
{
    static const char *const names[] = {"ESTOP","REMOTE","BATTERY","LINK","IMU","BARO","ENCODER"};
    for (uint8_t i = 0; i < 7; ++i)
        if (faults & (1u << i)) return names[i];
    return "";
}

void lcd_row(uint32_t now)
{
    static uint8_t row = 1;
    char text[17], value[12];
    uint16_t width, duty;
    outputs(&width, &duty);
    switch (page) {
    case 0:
        if (row == 1) {
            field(value, battery.valid, battery.pct, "----");
            snprintf(text, sizeof text, "%c %s B%s%% %c", state_name(), mode_name(),
                     value, battery.valid ? battery_level : '-');
        } else if (faults) {
            snprintf(text, sizeof text, "%02X %s ACK", (unsigned)faults, fault_name());
        } else {
            field(value, throttle.valid, throttle.pct, "----");
            snprintf(text, sizeof text, "F%02X T%s%% H%c", (unsigned)faults, value, link_ok ? '+' : '-');
        }
        break;
    case 1:
        if (row == 1) {
            field(value, rpm_valid, rpm, "----");
            snprintf(text, sizeof text, "T%u R%s", target, value);
        } else snprintf(text, sizeof text, "%u.%u%% %uus", duty/10u, duty%10u, width);
        break;
    case 2:
        if (row == 1) {
            if (baro_fresh(now) && baseline_ready) {
                uint32_t cm = (uint32_t)(altitude < 0 ? -altitude : altitude);
                snprintf(text, sizeof text, "Alt %c%lu.%02lum", altitude < 0 ? '-' : '+', cm/100, cm%100);
            } else strcpy(text, "Alt ----");
        } else {
            field(value, baro_fresh(now), (int32_t)pressure, "----");
            snprintf(text, sizeof text, "%sPa %s", value, baseline_ready ? "READY" : "CAL");
        }
        break;
    default:
        if (!imu_fresh(now)) strcpy(text, row == 1 ? "X---- Y----" : "Z---- T----");
        else if (row == 1) snprintf(text, sizeof text, "X%+d Y%+d", xyz[0], xyz[1]);
        else {
            int32_t y = xyz[1], z = xyz[2];
            int tilt = (int)roundf(57.29578f * atan2f((float)xyz[0], sqrtf((float)(y*y + z*z))));
            snprintf(text, sizeof text, "Z%+d T%+ddeg", xyz[2], tilt);
        }
    }
#if !SCOPE_TICK
    LATEbits.LATE2 = 1;
#endif
    WriteLCDLine(row, text);
#if !SCOPE_TICK
    LATEbits.LATE2 = 0;
#endif
    row = 3 - row;
}
