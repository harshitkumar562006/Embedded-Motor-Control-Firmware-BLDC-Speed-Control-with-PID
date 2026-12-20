/* control.c - the logic that runs every 1 ms. */
#include "control.h"
#include "config.h"

void control_init(control_t *c)
{
    pid_init(&c->pid, PID_KP, PID_KI, PID_KD, CONTROL_DT_S,
             PID_OUT_MIN, PID_OUT_MAX, PID_I_MIN, PID_I_MAX);
    fault_init(&c->fault);
    c->t_ms = 0;
    c->setpoint_rpm = 0.0f;
}

float control_profile_rpm(uint32_t t_ms)
{
    if (t_ms >= SP_STEP2_MS) { return SP_STEP2_RPM; }
    if (t_ms >= SP_STEP1_MS) { return SP_STEP1_RPM; }
    return 0.0f;
}

float control_step(control_t *c, float speed_rpm, float current_a)
{
    c->setpoint_rpm = control_profile_rpm(c->t_ms);

    /* 1. Safety first: look at the current BEFORE doing anything else. */
    fault_check_current(&c->fault, current_a, OC_LIMIT_A);

    float duty;
    if (fault_is_latched(&c->fault)) {
        duty = 0.0f;                        /* motor off while the fault is latched */
        pid_reset(&c->pid, speed_rpm);      /* do not let the integral wind up      */
    } else {
        duty = pid_update(&c->pid, c->setpoint_rpm, speed_rpm);
    }

    c->t_ms++;
    return duty;
}

void control_clear_fault(control_t *c)
{
    fault_clear(&c->fault);
    pid_reset(&c->pid, 0.0f);
    c->t_ms = 0;            /* restart the profile: a soft start from 0 rpm, not a
                               jump straight to 2000 rpm (which would re-trip the limit) */
}
