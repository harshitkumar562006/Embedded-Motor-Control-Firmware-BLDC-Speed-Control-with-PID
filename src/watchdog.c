/* watchdog.c - IWDG (Independent Watchdog).
 * It is a down-counter driven by its own 32 kHz RC oscillator (LSI), so it keeps
 * running even if the main clock or the software dies.  If the counter reaches 0
 * before we "kick" it, the chip RESETS. */
#include "stm32f4xx.h"
#include "config.h"
#include "watchdog.h"

void watchdog_init(void)
{
    IWDG->KR  = 0x5555;                 /* magic key: unlock the PR and RLR registers */
    IWDG->PR  = 3;                      /* prescaler /32  ->  32 kHz / 32 = 1 kHz  (1 count = 1 ms) */
    IWDG->RLR = IWDG_TIMEOUT_MS;        /* reload value: counts down from here, so time-out = this many ms */
    IWDG->KR  = 0xAAAA;                 /* load the counter with RLR */
    IWDG->KR  = 0xCCCC;                 /* start the watchdog (from now on it can not be stopped) */
}

void watchdog_kick(void)
{
    IWDG->KR = 0xAAAA;                  /* reload the counter */
}
