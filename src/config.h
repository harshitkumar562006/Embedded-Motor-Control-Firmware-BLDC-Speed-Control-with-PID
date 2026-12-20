/* config.h - all tunable numbers in ONE place.
 * The host test and the firmware both include this file, so they always
 * use the same gains and limits.  tools/check_params.py checks that the
 * Python / MATLAB copies of these numbers match. */
#ifndef CONFIG_H
#define CONFIG_H

/* ---------- Clocks (STM32F407 Discovery: 8 MHz crystal, PLL to 168 MHz) ---------- */
#define CPU_CLOCK_HZ          168000000UL  /* core clock                               */
#define APB1_CLOCK_HZ          42000000UL  /* APB1 bus = CPU / 4                       */
#define APB1_TIMER_CLOCK_HZ    84000000UL  /* timers on APB1 run at 2 x APB1 (TIM2)    */
#define APB2_TIMER_CLOCK_HZ   168000000UL  /* timers on APB2 run at 2 x 84 MHz (TIM1)  */

/* ---------- Control loop ---------- */
#define CONTROL_FREQ_HZ       1000u        /* PID runs 1000 times per second           */
#define CONTROL_DT_S          0.001f       /* = 1 / CONTROL_FREQ_HZ                    */
#define PWM_FREQ_HZ           20000u       /* PWM carrier, 20 kHz (above hearing)      */

/* ---------- PID gains (found with simulink/tune_pid.py) ---------- */
#define PID_KP                0.0006f      /* duty per rpm of error                    */
#define PID_KI                0.0075f      /* duty per (rpm * second)                  */
#define PID_KD                2.0e-6f      /* duty * second per rpm                    */
#define PID_OUT_MIN           0.0f         /* duty can not go below 0 %                */
#define PID_OUT_MAX           1.0f         /* ... or above 100 %                       */
#define PID_I_MIN             0.0f         /* integral clamp (anti-windup), in duty    */
#define PID_I_MAX             1.0f

/* ---------- Speed set-point profile ---------- */
#define SP_STEP1_MS           100u         /* at 0.1 s  go to ...                      */
#define SP_STEP1_RPM          1000.0f
#define SP_STEP2_MS           1000u        /* at 1.0 s  go to ...                      */
#define SP_STEP2_RPM          2000.0f

/* ---------- Protection ---------- */
#define OC_LIMIT_A            15.0f        /* over-current limit, amps                 */
#define IWDG_TIMEOUT_MS       100u         /* watchdog time-out                        */

/* ---------- Sensor scaling (same numbers are used by the plant model) ---------- */
#define SPEED_LSB_RPM         0.1f         /* plant speed register: 0.1 rpm per count  */
#define ADC_ZERO_COUNTS       2048.0f      /* 12-bit ADC reading that means 0 A        */
#define ADC_COUNTS_PER_AMP    102.4f       /* => full scale is about +/-20 A           */

#endif /* CONFIG_H */
