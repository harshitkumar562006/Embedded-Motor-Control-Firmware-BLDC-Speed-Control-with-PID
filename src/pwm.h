#ifndef PWM_H
#define PWM_H
void pwm_init(void);              /* TIM1 channel 1 on pin PA8, 20 kHz, duty = 0 */
void pwm_set_duty(float duty);    /* duty 0.0 .. 1.0 (values outside are clamped) */
#endif
