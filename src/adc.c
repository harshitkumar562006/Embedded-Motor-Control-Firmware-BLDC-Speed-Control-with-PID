/* adc.c - register-level ADC1 driver (hardware-path equivalent).
 * Renode has no ADC model for this chip, so this file is NOT used in the
 * simulated closed loop.  It is compiled and linked so you can see the real code. */
#include "stm32f4xx.h"
#include "adc.h"

#define ADC_TIMEOUT 100000u

void adc_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    GPIOA->MODER |= GPIO_MODER_MODER1;          /* 11 = analog mode for PA1 */

    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    ADC->CCR = ADC_CCR_ADCPRE_0;                /* ADC clock = APB2/4 = 21 MHz (max allowed is 36 MHz) */

    ADC1->SQR1 = 0;                             /* sequence length = 1 conversion */
    ADC1->SQR3 = 1;                             /* first (only) conversion = channel 1 */
    ADC1->SMPR2 = ADC_SMPR2_SMP1_1;             /* sample time 28 cycles for channel 1 */
    ADC1->CR2 = ADC_CR2_ADON;                   /* switch the ADC on */
}

uint16_t adc_read_raw(void)
{
    ADC1->CR2 |= ADC_CR2_SWSTART;               /* start one conversion */
    for (uint32_t i = 0; i < ADC_TIMEOUT; i++) {
        if (ADC1->SR & ADC_SR_EOC) {            /* end-of-conversion flag */
            return (uint16_t)ADC1->DR;          /* reading DR clears the flag */
        }
    }
    return 0;                                   /* time-out */
}
