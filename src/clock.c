/* clock.c - 8 MHz crystal -> PLL -> 168 MHz. */
#include "stm32f4xx.h"
#include "clock.h"

#define WAIT_LIMIT 100000u   /* give up waiting after this many loops (avoids hanging forever) */

/* Wait until (reg & mask) == want. Returns 0 if it happened, -1 on time-out. */
static int wait_for(volatile uint32_t *reg, uint32_t mask, uint32_t want)
{
    for (uint32_t i = 0; i < WAIT_LIMIT; i++) {
        if ((*reg & mask) == want) { return 0; }
    }
    return -1;
}

int clock_init(void)
{
    /* Enable the FPU (coprocessors CP10 and CP11, full access).  Without this
     * the first float instruction would crash with a UsageFault. */
    SCB->CPACR |= (3UL << 20) | (3UL << 22);
    __DSB();
    __ISB();

    /* 168 MHz needs 5 flash wait states; also switch on the flash prefetch + caches. */
    FLASH->ACR = FLASH_ACR_LATENCY_5WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;

    /* 1. Start the external 8 MHz crystal and wait until it is stable. */
    RCC->CR |= RCC_CR_HSEON;
    if (wait_for(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY) != 0) { return -1; }

    /* 2. PLL: 8 MHz / M(8) = 1 MHz;  x N(336) = 336 MHz;  / P(2) = 168 MHz (CPU);
     *         336 MHz / Q(7) = 48 MHz (USB, unused here). */
    RCC->PLLCFGR = (8UL   << RCC_PLLCFGR_PLLM_Pos)
                 | (336UL << RCC_PLLCFGR_PLLN_Pos)
                 | (0UL   << RCC_PLLCFGR_PLLP_Pos)       /* 0 means divide by 2 */
                 | (7UL   << RCC_PLLCFGR_PLLQ_Pos)
                 | RCC_PLLCFGR_PLLSRC_HSE;

    /* 3. Bus speeds: AHB = 168 MHz, APB1 = 168/4 = 42 MHz, APB2 = 168/2 = 84 MHz. */
    RCC->CFGR = RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;

    /* 4. Start the PLL, wait for lock, then make it the system clock. */
    RCC->CR |= RCC_CR_PLLON;
    if (wait_for(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY) != 0) { return -1; }

    RCC->CFGR |= RCC_CFGR_SW_PLL;
    if (wait_for(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL) != 0) { return -1; }
    return 0;
}
