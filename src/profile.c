/* profile.c - measure how many CPU cycles the control step needs. */
#include "stm32f4xx.h"
#include "profile.h"

void profile_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   /* turn on the debug/trace block (DWT lives in it) */
    DWT->CYCCNT = 0;                                  /* start from zero */
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;             /* count CPU clock cycles */
}

uint32_t profile_now(void)
{
    return DWT->CYCCNT;
}

void profile_record(profile_t *p, uint32_t cycles)
{
    p->last = cycles;
    if (cycles > p->max) { p->max = cycles; }
    p->sum += cycles;
    p->count++;
}
