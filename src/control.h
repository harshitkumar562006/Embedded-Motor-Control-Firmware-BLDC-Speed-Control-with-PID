/* control.h - one control step = set-point profile + fault check + PID.
 * No hardware here: the timer interrupt (main.c) feeds in sensor values and
 * writes the returned duty to the PWM.  The PC host test calls the same function. */
#ifndef CONTROL_H
#define CONTROL_H

#include <stdint.h>
#include "pid.h"
#include "fault.h"

typedef struct {
    pid_ctrl_t pid;
    fault_t    fault;
    uint32_t   t_ms;          /* time since start of the profile, in ms */
    float      setpoint_rpm;  /* current target speed                    */
} control_t;

void  control_init(control_t *c);
/* Call once per millisecond. Returns the PWM duty (0.0 .. 1.0). */
float control_step(control_t *c, float speed_rpm, float current_a);
/* Explicit reset after a fault: clears the latch and restarts the profile. */
void  control_clear_fault(control_t *c);
/* The target speed for a given time (0 -> 1000 rpm at 0.1 s -> 2000 rpm at 1.0 s). */
float control_profile_rpm(uint32_t t_ms);

#endif
