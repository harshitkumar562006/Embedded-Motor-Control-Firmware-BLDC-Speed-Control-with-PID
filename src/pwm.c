/* pwm.c - TIM1 channel 1 (pin PA8) makes the PWM signal.
 * NOTE: this drives ONE averaged "duty" output, which is the DC-equivalent of
 * the inverter.  A real BLDC drive would use 3 complementary channel pairs
 * and commutation logic (see README "Limitations"). */
#include "stm32f4xx.h"
#include "config.h"
#include "pwm.h"

void pwm_init(void)
{
    /* Pin PA8 -> alternate function 1 (= TIM1_CH1). */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    GPIOA->MODER   = (GPIOA->MODER & ~GPIO_MODER_MODER8) | GPIO_MODER_MODER8_1;   /* 10 = alternate function */
    GPIOA->OSPEEDR |= GPIO_OSPEEDER_OSPEEDR8;                                      /* fast edges */
    GPIOA->AFR[1]  = (GPIOA->AFR[1] & ~(0xFUL << 0)) | (1UL << 0);                 /* AF1 for pin 8 */

    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;

    TIM1->PSC = 0;                                          /* no prescaler: count at 168 MHz */
    TIM1->ARR = (APB2_TIMER_CLOCK_HZ / PWM_FREQ_HZ) - 1UL;  /* 168e6 / 20e3 - 1 = 8399 */
    TIM1->CCR1 = 0;                                         /* start with 0 % duty */

    /* Channel 1: PWM mode 1 (output is high while counter < CCR1) + preload,
     * so a new duty only takes effect at the start of the next PWM period. */
    TIM1->CCMR1 = (6UL << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
    TIM1->CCER  = TIM_CCER_CC1E;                            /* enable the channel 1 output pin */
    TIM1->BDTR  = TIM_BDTR_MOE;                             /* TIM1 is an "advanced" timer: outputs need MOE */
    TIM1->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;               /* buffered ARR, start counting */
    TIM1->EGR   = TIM_EGR_UG;                               /* load the registers */
}

void pwm_set_duty(float duty)
{
    if (duty < 0.0f) { duty = 0.0f; }       /* clamp to a legal range */
    if (duty > 1.0f) { duty = 1.0f; }
    /* duty 1.0 -> CCR1 = ARR+1, which means "always high" (100 %). */
    TIM1->CCR1 = (uint32_t)(duty * (float)(TIM1->ARR + 1UL));
}
