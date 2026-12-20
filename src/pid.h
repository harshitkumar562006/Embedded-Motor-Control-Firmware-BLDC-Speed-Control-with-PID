/* pid.h - a small PID controller.  No hardware access, so the SAME pid.c is
 * compiled for the STM32 and for the PC host test. */
#ifndef PID_H
#define PID_H

typedef struct {
    /* settings (do not change while running) */
    float kp, ki, kd;        /* gains                                  */
    float dt;                /* sample time in seconds (1 ms)          */
    float out_min, out_max;  /* output saturation                      */
    float i_min, i_max;      /* integral clamp (anti-windup)           */
    /* memory between calls */
    float integ;             /* running integral, already multiplied by ki */
    float prev_meas;         /* last measurement, for the D term       */
} pid_ctrl_t;

void  pid_init(pid_ctrl_t *p, float kp, float ki, float kd, float dt,
               float out_min, float out_max, float i_min, float i_max);
void  pid_reset(pid_ctrl_t *p, float meas);   /* forget the past                */
float pid_update(pid_ctrl_t *p, float setpoint, float meas); /* call once per dt */

#endif
