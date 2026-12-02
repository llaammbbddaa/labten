#include "lab.h"
#include <math.h>

Analog throttle, battery;
uint8_t battery_level = 'N';
int16_t xyz[3];
bool bad_imu_id, baseline_ready;
uint32_t imu_time, baro_time, pressure;
int32_t altitude, raw_altitude;
static bool have_imu, have_baro;
static uint32_t baseline, pressure_sum;
static uint8_t baseline_count;
static float filtered;

static void i2c_init(void)
{
    SSP2CON1 = 0;
    TRISD |= 0x03;
    SSP2STAT = 0x80;
    SSP2ADD = 39;
    SSP2CON2 = 0;
    PIR3bits.BCL2IF = 0;
    PIR3bits.SSP2IF = 0;
    SSP2CON1 = 0x28;
}

void sensors_init(void)
{
    ADCON1 = 0;
    ADCON2 = 0xa2;  /* Right justified, 8 TAD, Fosc/32 */
    ADCON0 = 1;
    SSP1STAT = 0;   /* Mode 3: idle high, change on falling edge */
    SSP1CON1 = 0x31;
    i2c_init();
}

static void analog_read(uint8_t channel, Analog *sample, uint32_t now)
{
    ADCON0 = (uint8_t)((channel << 2) | 1);
    uint16_t start = timer_us();
    ADCON0bits.GO = 1;
    while (ADCON0bits.GO) {
        if ((uint16_t)(timer_us() - start) >= 200u) {
            ADCON0 = 0;
            sample->valid = false;
            return;
        }
    }
    uint16_t raw = ((uint16_t)ADRESH << 8) | ADRESL;
    sample->pct = (uint8_t)((uint32_t)raw * 100u / 1023u);
    sample->tick = now;
    sample->valid = true;
}

static void update_battery(void)
{
    static uint8_t consecutive;
    static bool low;
    if (!battery.valid) {
        consecutive = 0;
        return;
    }
    if (battery.pct <= 35 && !low) {
        low = true;
        chirps(1);
    } else if (battery.pct > 40) {
        low = false;
    }
    if (battery.pct > 20)
        consecutive = 0;
    else if (consecutive < 3)
        ++consecutive;
    if (consecutive == 3) {
        battery_level = 'C';
        latch(BATTERY);
    } else if (battery_level != 'C' || battery.pct > 25) {
        battery_level = low ? 'L' : 'N';
    }
}

void sample_adc(uint32_t now)
{
    analog_read(0, &throttle, now);
    analog_read(1, &battery, now);
    update_battery();
}

static bool spi_byte(uint8_t out, uint8_t *in)
{
    uint16_t start = timer_us();
    SSP1BUF = out;
    while (!SSP1STATbits.BF) {
        if ((uint16_t)(timer_us() - start) >= 100u) {
            SSP1CON1 = 0;
            (void)SSP1BUF;
            SSP1CON1 = 0x31;
            return false;
        }
    }
    *in = SSP1BUF;
    return true;
}

static bool lis_transfer(uint8_t cmd, uint8_t *data, uint8_t count)
{
    uint8_t discard;
    LATBbits.LATB5 = 0;
    bool ok = spi_byte(cmd, &discard);
    while (ok && count--) {
        if (cmd & 0x80)
            ok = spi_byte(0, data);
        else
            ok = spi_byte(*data, &discard);
        ++data;
    }
    LATBbits.LATB5 = 1;
    return ok;
}

static bool lis_config(uint8_t reg, uint8_t value)
{
    uint8_t check;
    return lis_transfer(reg, &value, 1) &&
           lis_transfer(reg | 0x80, &check, 1) && check == value;
}

void sample_imu(uint32_t now)
{
    static bool configured;
    uint8_t data[6];
    if (!lis_transfer(0x8f, data, 1)) {
        configured = false;
        return;
    }
    if (data[0] != 0x33) {
        configured = false;
        bad_imu_id = true;
        have_imu = false;
        return;
    }
    if (!configured)
        configured = lis_config(0x20, 0x47) && lis_config(0x23, 0x88);
    if (!configured || !lis_transfer(0xa7, data, 1) || !(data[0] & 8) ||
        !lis_transfer(0xe8, data, 6)) return;
    for (uint8_t i = 0; i < 3; ++i) {
        uint16_t word = (uint16_t)data[i*2+1] << 8 | data[i*2];
        xyz[i] = (int16_t)word / 16;
    }
    bad_imu_id = false;
    have_imu = true;
    imu_time = now;
}

bool imu_fresh(uint32_t now) { return have_imu && now - imu_time <= 100; }
bool baro_fresh(uint32_t now) { return have_baro && now - baro_time <= 500; }

/* One budget covers every byte, repeated START and STOP. */
static uint16_t bus_start;
static bool i2c_wait(void)
{
    while (!(PIR3bits.SSP2IF || PIR3bits.BCL2IF)) {
        if ((uint16_t)(timer_us() - bus_start) >= 4000u) return false;
    }
    PIR3bits.SSP2IF = 0;
    return !PIR3bits.BCL2IF && (uint16_t)(timer_us() - bus_start) < 4000u;
}

static bool i2c_send(uint8_t value)
{
    SSP2BUF = value;
    return !SSP2CON1bits.WCOL && i2c_wait() && !SSP2CON2bits.ACKSTAT;
}

static bool bmp_transfer(uint8_t reg, uint8_t *data, uint8_t count, bool read)
{
    bus_start = timer_us();
    while ((SSP2CON2 & 0x1f) || (SSP2STAT & 4)) {
        if ((uint16_t)(timer_us() - bus_start) >= 4000u) goto failed;
    }
    SSP2CON2bits.SEN = 1;
    if (!i2c_wait() || !i2c_send(BMP_ADDRESS << 1) || !i2c_send(reg)) goto failed;
    if (read) {
        SSP2CON2bits.RSEN = 1;
        if (!i2c_wait() || !i2c_send((BMP_ADDRESS << 1) | 1)) goto failed;
        while (count) {
            SSP2CON2bits.RCEN = 1;
            if (!i2c_wait() || !SSP2STATbits.BF) goto failed;
            *data++ = SSP2BUF;
            SSP2CON2bits.ACKDT = (--count == 0);
            SSP2CON2bits.ACKEN = 1;
            if (!i2c_wait()) goto failed;
        }
    } else if (!i2c_send(*data)) goto failed;
    SSP2CON2bits.PEN = 1;
    if (i2c_wait()) return true;
failed:
    SSP2CON2bits.PEN = 1;
    uint16_t stop = timer_us();
    while (SSP2CON2bits.PEN && (uint16_t)(timer_us() - stop) < 150u) {}
    i2c_init();
    return false;
}

static bool bmp_write(uint8_t reg, uint8_t val) { return bmp_transfer(reg, &val, 1, false); }

static struct {
    uint16_t t1, p1;
    int16_t t2, t3, p2, p3, p4, p5, p6, p7, p8, p9;
} cal;

static uint16_t word_le(const uint8_t *p) { return (uint16_t)p[1] << 8 | p[0]; }
static int32_t unpack20(const uint8_t *p)
{
    return ((int32_t)p[0] << 12) | ((uint16_t)p[1] << 4) | (p[2] >> 4);
}

/* Bosch BMP280 datasheet, Appendix 8.2, integer pressure in Pa. */
static bool compensate(const uint8_t *data, uint32_t *result)
{
    int32_t t = unpack20(data + 3), adc_p = unpack20(data);
    if (t == 0x80000L || adc_p == 0x80000L) return false;
    int32_t delta = (t >> 4) - cal.t1;
    int32_t fine = ((((t >> 3) - 2L*cal.t1) * cal.t2) >> 11)
                 + ((((delta * delta) >> 12) * cal.t3) >> 14);
    int32_t temp = (fine*5 + 128) >> 8;
    if (temp < -4000 || temp > 8500) return false;

    int32_t a = (fine >> 1) - 64000;
    int32_t square = (a >> 2) * (a >> 2);
    int32_t b = (square >> 11)*cal.p6 + 2*a*cal.p5;
    b = (b >> 2) + 65536L*cal.p4;
    a = (((cal.p3 * (square >> 13)) >> 3) + ((cal.p2 * a) >> 1)) >> 18;
    uint32_t divisor = ((uint32_t)(32768L + a) * cal.p1) >> 15;
    if (!divisor) return false;
    uint32_t p = (uint32_t)(1048576L - adc_p - (b >> 12)) * 3125UL;
    p = p < 0x80000000UL ? (2*p)/divisor : 2*(p/divisor);
    a = (cal.p9 * (int32_t)(((p >> 3)*(p >> 3)) >> 13)) >> 12;
    b = ((int32_t)(p >> 2) * cal.p8) >> 13;
    p = (uint32_t)((int32_t)p + ((a + b + cal.p7) >> 4));
    if (p < 30000 || p > 110000) return false;
    *result = p;
    return true;
}

void reset_baseline(void)
{
    baseline_ready = false;
    baseline_count = 0;
    pressure_sum = 0;
}

static void update_altitude(uint32_t now)
{
    bool seed = !baseline_ready;
    if (seed) {
        /* The operator holds the board stationary for the 20-sample zero. */
        if (state != DISARMED || faults) return;
        pressure_sum += pressure;
        if (++baseline_count < 20) return;
        baseline = pressure_sum / 20;
        baseline_ready = true;
    }
    float h = 4433000.0f * (1.0f - powf((float)pressure / (float)baseline, 0.1903f));
    raw_altitude = (int32_t)roundf(h);
    if (seed) filtered = (float)raw_altitude;
    else filtered += ALT_FILTER_BETA * ((float)raw_altitude - filtered);
    altitude = (int32_t)roundf(filtered);
#if LOG_ALTITUDE
    alt_line(now);
#endif
}

void sample_baro(uint32_t now)
{
    enum { IDENTIFY, TRIMS, CONFIGURE, SAMPLE };
    static uint8_t phase;
    uint8_t data[24];
    switch (phase) {
    case IDENTIFY:
        if (bmp_transfer(0xd0, data, 1, true) && data[0] == 0x58 &&
            bmp_write(0xe0, 0xb6)) phase = TRIMS;
        return;
    case TRIMS:
        if (!bmp_transfer(0xf3, data, 1, true)) break;
        if (data[0] & 1) return;
        if (!bmp_transfer(0x88, data, 24, true)) break;
        cal.t1 = word_le(data);
        cal.t2 = (int16_t)word_le(data+2);
        cal.t3 = (int16_t)word_le(data+4);
        cal.p1 = word_le(data+6);
        cal.p2 = (int16_t)word_le(data+8);
        cal.p3 = (int16_t)word_le(data+10);
        cal.p4 = (int16_t)word_le(data+12);
        cal.p5 = (int16_t)word_le(data+14);
        cal.p6 = (int16_t)word_le(data+16);
        cal.p7 = (int16_t)word_le(data+18);
        cal.p8 = (int16_t)word_le(data+20);
        cal.p9 = (int16_t)word_le(data+22);
        if (!cal.p1 || cal.p1 == 0xffff) break;
        phase = CONFIGURE;
        return;
    case CONFIGURE:
        if (!bmp_write(0xf5, 0) || !bmp_write(0xf4, 0x57)) break;
        phase = SAMPLE;
        return;
    case SAMPLE:
        if (!bmp_transfer(0xf7, data, 6, true) || !compensate(data, &pressure)) break;
        have_baro = true;
        baro_time = now;
        update_altitude(now);
        return;
    }
    phase = IDENTIFY;
}
