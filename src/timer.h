#ifndef TIMER_H
#define TIMER_H
/* TIM2 = the 1 kHz "control tick".  Its update interrupt calls TIM2_IRQHandler (main.c). */
void timer_ctrl_init(void);
#endif
