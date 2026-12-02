#ifndef BENCH_H
#define BENCH_H

/* Clean and Build after changing the stage or any station measurement. */
#ifndef LAB_STAGE
#define LAB_STAGE 1                 /* 1 = A (VM and servo unplugged), 2 = B, 3 = C */
#endif
#if LAB_STAGE < 1 || LAB_STAGE > 3
#error Invalid lab stage
#endif

#define BUZZER_ACTIVE_HIGH 1
#define BMP_ADDRESS 0x76u
#define SERVO_MIN_US 1000u          /* Initial waveform limits. Measure free travel. */
#define SERVO_MAX_US 2000u
#define DUTY_CAP_X10 0u             /* Enter the cap for the motor label and supply. */
#define EDGES_IN_TEN_TURNS 0UL      /* Rising A edges at the output shaft */
#define START_DUTY_X10 0u
#define MAX_EDGE_SPACING_MS 0UL
#define START_GRACE_MS 300u
#define KP_X1000 0L                 /* 1000 times gain in percent duty per RPM */
/* Append at least five measured {shaft RPM, applied tenths-percent} pairs. */
#define MOTOR_CURVE {{0u, 0u}}
#define ALT_FILTER_BETA 0.25f
#define LOG_ALTITUDE 1
#define SCOPE_TICK 0                /* Use RE2 for Timer0 pulses instead of LCD timing. */

#if DUTY_CAP_X10 > 1000 || SERVO_MIN_US < 1000 || SERVO_MIN_US > 1500 || SERVO_MAX_US < 1500 || SERVO_MAX_US > 2000
#error Check duty and servo limits
#endif
#if START_DUTY_X10 > DUTY_CAP_X10 || KP_X1000 < 0
#error Check encoder and gain settings
#endif
#endif
