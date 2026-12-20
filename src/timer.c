/* timer.c - TIM2 generates the 1 kHz interrupt that runs the control loop. */
#include "stm32f4xx.h"
#include "config.h"
#include "timer.h"

void timer_ctrl_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;          /* give TIM2 a clock */

    /* TIM2 clock is 84 MHz.  Prescaler divides it to 1 MHz (1 count = 1 us).
     * Then it counts 0..ARR and fires an "update" event, so the period is
     * (ARR+1) us = 1000 us = 1 ms  ->  1 kHz. */
    TIM2->PSC = (APB1_TIMER_CLOCK_HZ / 1000000UL) - 1UL;   /* 83  */
    TIM2->ARR = (1000000UL / CONTROL_FREQ_HZ) - 1UL;       /* 999 */

    TIM2->EGR = TIM_EGR_UG;                      /* load PSC/ARR now (this sets the update flag) ... */
    TIM2->SR  = 0;                               /* ... so clear it, or we get a false first interrupt */

    TIM2->DIER = TIM_DIER_UIE;                   /* interrupt on update event */
    NVIC_SetPriority(TIM2_IRQn, 1);              /* only interrupt we use; priority value is not critical */
    NVIC_EnableIRQ(TIM2_IRQn);

    TIM2->CR1 = TIM_CR1_CEN;                     /* start counting */
}
