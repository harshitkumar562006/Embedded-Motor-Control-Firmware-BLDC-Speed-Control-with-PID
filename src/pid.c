/* pid.c - discrete PID with anti-windup and output saturation. */
#include "pid.h"

/* Return x limited to the range [lo, hi]. */
static float clampf(float x, float lo, float hi)
{
    if (x < lo) { return lo; }
    if (x > hi) { return hi; }
    return x;
}

void pid_init(pid_ctrl_t *p, float kp, float ki, float kd, float dt,
              float out_min, float out_max, float i_min, float i_max)
{
    p->kp = kp;  p->ki = ki;  p->kd = kd;
    p->dt = dt;
    p->out_min = out_min;  p->out_max = out_max;
    p->i_min = i_min;      p->i_max = i_max;
    pid_reset(p, 0.0f);
}

void pid_reset(pid_ctrl_t *p, float meas)
{
    p->integ = 0.0f;         /* no accumulated error */
    p->prev_meas = meas;     /* so the D term does not see a fake jump */
}

float pid_update(pid_ctrl_t *p, float setpoint, float meas)
{
    float err = setpoint - meas;                    /* how far are we from the target? */

    /* I term: add up error over time.  ki is folded in here so that the clamp
     * below limits the I term in "duty" units (anti-windup). */
    p->integ += p->ki * err * p->dt;
    p->integ = clampf(p->integ, p->i_min, p->i_max);

    /* D term on the MEASUREMENT (not the error) so a set-point step does not
     * create a huge spike ("derivative kick"). */
    float d_term = -p->kd * (meas - p->prev_meas) / p->dt;
    p->prev_meas = meas;

    float out = p->kp * err + p->integ + d_term;    /* P + I + D */
    return clampf(out, p->out_min, p->out_max);     /* output saturation: duty in 0..1 */
}
