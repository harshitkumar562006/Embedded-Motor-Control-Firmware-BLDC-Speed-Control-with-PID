/* motor_model.c - integrates the motor equations with the 4th-order Runge-Kutta method. */
#include "motor_model.h"

#define PI 3.14159265358979323846
#define SUBSTEPS 20            /* 1 ms / 20 = 50 us per RK4 step: plenty accurate (L/R = 0.83 ms) */

/* Time derivatives of the two states (i, w). */
static void deriv(const motor_t *m, double i, double w, double duty, double *di, double *dw)
{
    *di = (M_VDC * duty - M_R * i - M_KE * w) / M_L;
    *dw = m->stalled ? 0.0 : (M_KT * i - M_B * w - m->t_load) / M_J;
}

void motor_init(motor_t *m)
{
    m->i = 0.0;  m->w = 0.0;  m->t_load = 0.0;  m->stalled = 0;
}

void motor_advance(motor_t *m, double duty, double dt)
{
    double h = dt / SUBSTEPS;
    for (int s = 0; s < SUBSTEPS; s++) {
        double k1i, k1w, k2i, k2w, k3i, k3w, k4i, k4w;
        deriv(m, m->i,               m->w,               duty, &k1i, &k1w);
        deriv(m, m->i + 0.5*h*k1i,   m->w + 0.5*h*k1w,   duty, &k2i, &k2w);
        deriv(m, m->i + 0.5*h*k2i,   m->w + 0.5*h*k2w,   duty, &k3i, &k3w);
        deriv(m, m->i + h*k3i,       m->w + h*k3w,       duty, &k4i, &k4w);
        m->i += h / 6.0 * (k1i + 2.0*k2i + 2.0*k3i + k4i);
        m->w += h / 6.0 * (k1w + 2.0*k2w + 2.0*k3w + k4w);
        if (m->stalled) { m->w = 0.0; }     /* a locked rotor does not move */
    }
}

double motor_speed_rpm(const motor_t *m)
{
    return m->w * 60.0 / (2.0 * PI);
}
