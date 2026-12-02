#ifndef LAB_H
#define LAB_H
#include <xc.h>
#include <stdint.h>
#include <stdbool.h>
#include "bench.h"

enum { DISARMED, ARMED, FAULT };
enum { ESTOP=1, REMOTE=2, BATTERY=4, LINK=8, IMU=16, BARO=32, ENCODER=64 };
enum { SAFETY_JOB, ADC_JOB, IMU_JOB, SPEED_JOB, BARO_JOB, UART_JOB, LCD_JOB, JOBS };

typedef struct {
    uint32_t tick;
    bool valid;
    uint8_t pct;
} Analog;
extern Analog throttle, battery;
extern uint8_t battery_level; /* 'N', 'L', 'C' */
extern int16_t xyz[3];
extern bool bad_imu_id, baseline_ready;
extern uint32_t imu_time, baro_time, pressure;
extern int32_t altitude, raw_altitude;
extern volatile uint8_t state, faults;
extern bool rpm_mode, link_ok, rpm_valid;
extern uint8_t page;
extern uint16_t rpm, target;
extern volatile uint16_t frame_width, applied, edge_total, capture_time;
extern volatile uint8_t encoder_b, remote_pending;
extern uint32_t job_max[JOBS], gap_window, gap_max;

uint16_t timer_us(void);
uint32_t milliseconds(void);
void sensors_init(void);
void sample_adc(uint32_t now);
void sample_imu(uint32_t now);
void sample_baro(uint32_t now);
bool imu_fresh(uint32_t now);
bool baro_fresh(uint32_t now);
void reset_baseline(void);
void chirps(uint8_t count);
void latch(uint8_t bits);
void serial_init(void);
void serial_rx_isr(void);
void serial_tx_isr(void);
void commands(uint32_t now);
void heartbeat(uint32_t now);
void boot_lines(const char *cause);
void refused(const char *reason);
void telemetry(uint32_t now);
void alt_line(uint32_t now);
void lcd_row(uint32_t now);
void service_reports(void);
#endif
