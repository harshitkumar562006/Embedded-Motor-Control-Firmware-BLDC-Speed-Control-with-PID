/* main.c - start-up, the 1 kHz control interrupt, and the slow main loop.
 *
 *   TIM2 interrupt (every 1 ms)  : read sensors -> control_step() -> set PWM duty
 *   main loop (as fast as it can): kick watchdog, read button, print status once a second
 */
#include "stm32f4xx.h"
#include "config.h"
#include "sensor_scale.h"
#include "control.h"
#include "clock.h"
#include "timer.h"
#include "pwm.h"
#include "uart.h"
#include "watchdog.h"
#include "profile.h"
#include "sensors.h"

/* ---- Data shared between the interrupt and the main loop ----
 * "volatile" tells the compiler the value can change behind its back (in the ISR). */
static control_t g_ctrl;                       /* used ONLY by the ISR */
static profile_t g_prof;                       /* written by the ISR, read (briefly) by main */
static volatile uint32_t g_tick_count;         /* +1 every control step: the "heartbeat" */
static volatile uint8_t  g_clear_request;      /* set by main (button), consumed by the ISR */
static volatile int32_t  g_speed_x10;          /* telemetry copies for printing */
static volatile int32_t  g_current_ma;
static volatile int32_t  g_duty_permille;
static volatile int32_t  g_setpoint_rpm;
static volatile uint8_t  g_fault_flag;
static volatile int32_t  g_trip_ma;

/* ================= The control interrupt: runs every 1 ms ================= */
void TIM2_IRQHandler(void)
{
    uint32_t t_start = profile_now();              /* timing starts here */

    TIM2->SR = ~TIM_SR_UIF;                        /* clear the update flag (write 0 to it), or the ISR re-enters forever */

    /* 1. Measure. */
    float speed_rpm  = sensors_speed_rpm();
    float current_a  = sensors_current_a();

    /* 2. If main asked for a fault reset (button), do it here: the ISR owns g_ctrl. */
    if (g_clear_request) {
        g_clear_request = 0;
        control_clear_fault(&g_ctrl);
    }

    /* 3. Decide: set-point profile + over-current check + PID. */
    float duty = control_step(&g_ctrl, speed_rpm, current_a);

    /* 4. Act. */
    pwm_set_duty(duty);

    /* 5. Bookkeeping (copies for the main loop to print). */
    g_tick_count++;
    g_speed_x10     = (int32_t)(speed_rpm * 10.0f);
    g_current_ma    = (int32_t)(current_a * 1000.0f);
    g_duty_permille = (int32_t)(duty * 1000.0f);
    g_setpoint_rpm  = (int32_t)g_ctrl.setpoint_rpm;
    g_fault_flag    = (uint8_t)fault_is_latched(&g_ctrl.fault);
    g_trip_ma       = (int32_t)(g_ctrl.fault.trip_current_a * 1000.0f);

    profile_record(&g_prof, profile_now() - t_start);   /* timing ends here (before the sim-only log) */

    sensors_sim_log(g_ctrl.setpoint_rpm, g_fault_flag); /* simulation only: CSV row in the plant */
}

/* Is the user button (PA0, high when pressed) down? */
static int button_pressed(void)
{
    return (GPIOA->IDR & GPIO_IDR_ID0) != 0;
}

static void print_status(uint32_t seconds, const profile_t *p)
{
    uint32_t avg = (p->count != 0u) ? (p->sum / p->count) : 0u;
    uint32_t cycles_per_tick = CPU_CLOCK_HZ / CONTROL_FREQ_HZ;              /* 168000 cycles in 1 ms */
    uint32_t load_x100 = (avg * 10000u) / cycles_per_tick;                  /* CPU load in 0.01 % units */
    uart_puts("t="); uart_put_i32((int32_t)seconds);
    uart_puts("s set="); uart_put_i32(g_setpoint_rpm);
    uart_puts(" rpm="); uart_put_i32(g_speed_x10 / 10);
    uart_puts(" mA="); uart_put_i32(g_current_ma);
    uart_puts(" duty_pm="); uart_put_i32(g_duty_permille);
    uart_puts(" fault="); uart_put_i32(g_fault_flag);
    uart_puts(" | loop cyc last="); uart_put_i32((int32_t)p->last);
    uart_puts(" avg="); uart_put_i32((int32_t)avg);
    uart_puts(" max="); uart_put_i32((int32_t)p->max);
    uart_puts(" load_x0.01%="); uart_put_i32((int32_t)load_x100);
    uart_puts("\r\n");
}

int main(void)
{
    if (clock_init() != 0) {            /* 168 MHz + FPU. If the crystal fails, stop: timing would be wrong. */
        for (;;) { }
    }
    uart_init();
    uart_puts("\r\nBOOT bldc-pid-stm32");
    if (RCC->CSR & RCC_CSR_WDGRSTF) {   /* did the last reset come from the watchdog? */
        uart_puts("  (reset cause: WATCHDOG)");
    }
    uart_puts("\r\n");
    RCC->CSR |= RCC_CSR_RMVF;           /* clear the reset-cause flags */

    pwm_init();
    sensors_init();
    control_init(&g_ctrl);
    profile_init();
    watchdog_init();                    /* from here on we must kick it */
    timer_ctrl_init();                  /* start the 1 kHz interrupt last, when everything is ready */

    uint32_t last_seen_tick = 0;
    uint32_t next_print_tick = CONTROL_FREQ_HZ;       /* first print after 1 s */
    int button_was_down = 0;

    for (;;) {
        /* Watchdog: kick ONLY if the control loop has run since the last kick.
         * So the watchdog catches a dead interrupt AND a hung main loop. */
        uint32_t now_tick = g_tick_count;
        if (now_tick != last_seen_tick) {
            last_seen_tick = now_tick;
            watchdog_kick();
        }

        /* Button: a new press asks the ISR to clear a latched fault. */
        int down = button_pressed();
        if (down && !button_was_down) {
            g_clear_request = 1;
            uart_puts("BUTTON: fault reset requested\r\n");
        }
        button_was_down = down;

#ifdef DEMO_WDG_HANG_MS
        /* Demo: pretend the main loop hangs.  The watchdog must reset the chip. */
        if (now_tick >= DEMO_WDG_HANG_MS) {
            uart_puts("DEMO: main loop hung, no more watchdog kicks\r\n");
            for (;;) { }
        }
#endif

        /* Print one status line per second. */
        if (now_tick >= next_print_tick) {
            next_print_tick += CONTROL_FREQ_HZ;
            profile_t snap;
            __disable_irq();                       /* copy + reset the window without the ISR changing it */
            snap = g_prof;
            g_prof.sum = 0;  g_prof.count = 0;     /* start a new 1 s window (max keeps the all-time worst) */
            __enable_irq();
            print_status(now_tick / CONTROL_FREQ_HZ, &snap);
            if (g_fault_flag) {
                uart_puts("FAULT: over-current latched, trip mA="); uart_put_i32(g_trip_ma);
                uart_puts("\r\n");
            }
        }
    }
}
