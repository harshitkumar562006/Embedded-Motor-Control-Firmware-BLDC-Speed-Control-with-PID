/* test_pid.c - closed-loop test on the PC, no Renode needed.
 *
 * It compiles the SAME src/pid.c, src/control.c and src/fault.c as the firmware and
 * connects them to the C motor model.  Sensors are quantised exactly like the
 * Renode plant does (speed in 0.1 rpm steps, current as 12-bit ADC counts).
 *
 * Test 1: speed profile 0 -> 1000 -> 2000 rpm. Checks overshoot, settling time, no false trip.
 * Test 2: rotor stall at 1.5 s. Checks the over-current latch trips, duty goes to 0,
 *         the fault stays latched, and an explicit clear restarts the motor.
 * Exit code 0 = all checks passed.
 *
 * Usage:  ./test_pid [output_dir]     (CSV files are written to output_dir, default ../results) */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "motor_model.h"
#include "control.h"
#include "config.h"
#include "sensor_scale.h"

#define N_TICKS_1  2001          /* 0 .. 2.000 s */
#define N_TICKS_2  3001          /* 0 .. 3.000 s */

typedef struct { double t, sp, speed, amps, duty; int fault; } row_t;

/* One control tick: sense (with quantisation), decide, act. Returns the duty used. */
static double tick(control_t *c, motor_t *m, double *speed_out, double *amps_out)
{
    double speed = motor_speed_rpm(m);
    double amps  = m->i;
    /* quantise like the plant registers do */
    float speed_q = roundf((float)speed / SPEED_LSB_RPM) * SPEED_LSB_RPM;
    float amps_q  = sensor_counts_to_amps(sensor_amps_to_counts((float)amps));
    float duty = control_step(c, speed_q, amps_q);
    *speed_out = speed;  *amps_out = amps;
    return duty;
}

/* Step response numbers for a step at t0 (s) from y0 to y1 inside [t0, t1). */
static void step_metrics(const row_t *r, int n, double t0, double t1, double y0, double y1,
                         double *rise, double *os_pct, double *settle)
{
    double size = y1 - y0, lo = y0 + 0.1 * size, hi = y0 + 0.9 * size;
    double t10 = -1.0, t90 = -1.0, peak = y0, last_out = t0;
    for (int k = 0; k < n; k++) {
        if (r[k].t < t0 - 1e-9 || r[k].t >= t1 - 1e-9) { continue; }
        double y = r[k].speed;
        if (t10 < 0.0 && y >= lo) { t10 = r[k].t; }
        if (t90 < 0.0 && y >= hi) { t90 = r[k].t; }
        if (y > peak) { peak = y; }
        if (fabs(y - y1) > 0.02 * fabs(size)) { last_out = r[k].t; }   /* 2 % band */
    }
    *rise   = (t10 >= 0.0 && t90 >= 0.0) ? (t90 - t10) : -1.0;
    *os_pct = (peak > y1) ? (peak - y1) / size * 100.0 : 0.0;
    *settle = last_out - t0 + CONTROL_DT_S;
}

static int check(int ok, const char *what)
{
    printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
    return ok ? 0 : 1;
}

static void write_csv(const char *path, const row_t *r, int n)
{
    FILE *f = fopen(path, "w");
    if (!f) { fprintf(stderr, "cannot write %s\n", path); exit(2); }
    fprintf(f, "t_s,setpoint_rpm,speed_rpm,current_A,duty,fault\n");
    for (int k = 0; k < n; k++) {
        fprintf(f, "%.4f,%.1f,%.3f,%.4f,%.5f,%d\n", r[k].t, r[k].sp, r[k].speed, r[k].amps, r[k].duty, r[k].fault);
    }
    fclose(f);
}

int main(int argc, char **argv)
{
    const char *outdir = (argc > 1) ? argv[1] : "../results";
    char path[512];
    int failures = 0;
    static row_t rows[N_TICKS_2];

    /* ---------------- Test 1: speed profile ---------------- */
    {
        control_t c;  motor_t m;
        control_init(&c);  motor_init(&m);
        double peak_a = 0.0;
        for (int k = 0; k < N_TICKS_1; k++) {
            double sp, a;
            double duty = tick(&c, &m, &sp, &a);
            rows[k] = (row_t){ k * 0.001, c.setpoint_rpm, sp, a, duty, fault_is_latched(&c.fault) };
            if (fabs(a) > peak_a) { peak_a = fabs(a); }
            motor_advance(&m, duty, CONTROL_DT_S);
        }
        snprintf(path, sizeof path, "%s/host_sim.csv", outdir);
        write_csv(path, rows, N_TICKS_1);

        double r1, o1, s1, r2, o2, s2;
        step_metrics(rows, N_TICKS_1, 0.1, 1.0, 0.0, 1000.0, &r1, &o1, &s1);
        step_metrics(rows, N_TICKS_1, 1.0, 2.0, 1000.0, 2000.0, &r2, &o2, &s2);
        printf("TEST 1: speed profile (host simulation)\n");
        printf("  step 0->1000 rpm @0.1 s : rise(10-90%%)=%.3f s  overshoot=%.2f %%  settling(2%%)=%.3f s\n", r1, o1, s1);
        printf("  step 1000->2000 rpm @1 s: rise(10-90%%)=%.3f s  overshoot=%.2f %%  settling(2%%)=%.3f s\n", r2, o2, s2);
        printf("  peak current = %.2f A (limit %.1f A)\n", peak_a, (double)OC_LIMIT_A);
        failures += check(o1 < 10.0 && o2 < 10.0, "overshoot < 10 % on both steps");
        failures += check(s1 < 0.3 && s2 < 0.3,   "settling time < 0.3 s on both steps");
        failures += check(peak_a < OC_LIMIT_A,    "peak current below the over-current limit (no false trip)");
        failures += check(!fault_is_latched(&c.fault), "no fault latched during normal run");
    }

    /* ---------------- Test 2: stall -> over-current fault ---------------- */
    {
        control_t c;  motor_t m;
        control_init(&c);  motor_init(&m);
        int trip_tick = -1;
        int duty_zero_while_latched = 1;     /* duty must be exactly 0 whenever the fault is latched */
        int stayed_latched = 1;              /* must stay latched from trip until the explicit clear  */
        double trip_amps = 0.0, speed_end = 0.0;
        for (int k = 0; k < N_TICKS_2; k++) {
            if (k == 1500) { m.stalled = 1; }                          /* inject stall at 1.5 s            */
            if (k == 1800) { m.stalled = 0; }                          /* stall goes away at 1.8 s         */
            if (k == 2000) { control_clear_fault(&c); }                /* explicit reset (button) at 2.0 s */
            double sp, a;
            double duty = tick(&c, &m, &sp, &a);
            int latched = fault_is_latched(&c.fault);
            if (latched && trip_tick < 0) { trip_tick = k;  trip_amps = a; }
            if (latched && duty != 0.0)   { duty_zero_while_latched = 0; }
            if (trip_tick >= 0 && k < 2000 && !latched) { stayed_latched = 0; }
            rows[k] = (row_t){ k * 0.001, c.setpoint_rpm, sp, a, duty, latched };
            motor_advance(&m, duty, CONTROL_DT_S);
            speed_end = sp;
        }
        snprintf(path, sizeof path, "%s/host_fault.csv", outdir);
        write_csv(path, rows, N_TICKS_2);

        printf("TEST 2: stall injected at 1.500 s, stall removed at 1.800 s, fault reset at 2.000 s\n");
        printf("  fault latched at t=%.3f s (current %.2f A, limit %.1f A)\n",
               trip_tick * 0.001, trip_amps, (double)OC_LIMIT_A);
        failures += check(trip_tick >= 1500 && trip_tick <= 1510, "fault latches within 10 ms of the stall");
        failures += check(duty_zero_while_latched,                "duty is exactly 0 while the fault is latched");
        failures += check(stayed_latched,                         "fault STAYS latched after the stall is removed");
        failures += check(!fault_is_latched(&c.fault),            "explicit clear removes the fault");
        failures += check(speed_end > 900.0,                      "motor restarts after the clear (speed > 900 rpm at 3.0 s)");
    }

    printf("\n%s\n", failures == 0 ? "ALL CHECKS PASSED" : "SOME CHECKS FAILED");
    return failures;
}
