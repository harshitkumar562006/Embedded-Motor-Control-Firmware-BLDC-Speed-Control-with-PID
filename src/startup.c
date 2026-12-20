/* startup.c - the very first code that runs after reset, plus the interrupt vector table.
 *
 * What happens at power-on:
 *   1. The CPU reads the first two words of flash: the initial stack pointer and the
 *      address of Reset_Handler, and jumps there.
 *   2. Reset_Handler gets C ready: it copies initialised variables (.data) from flash
 *      into RAM and clears the uninitialised ones (.bss) to zero.
 *   3. It then calls main(). */
#include <stdint.h>
#include "stm32f4xx.h"

extern uint32_t _estack;                        /* top of RAM (from the linker script) */
extern uint32_t _sidata, _sdata, _edata;        /* .data: source in flash, start/end in RAM */
extern uint32_t _sbss, _ebss;                   /* .bss : start/end in RAM */
int main(void);

void Reset_Handler(void);
void Default_Handler(void);

/* Every handler we do not write ourselves points to Default_Handler (an endless loop).
 * "weak" means: if another file defines a function with this name, that one wins. */
void NMI_Handler(void)        __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler(void)  __attribute__((weak, alias("Default_Handler")));
void MemManage_Handler(void)  __attribute__((weak, alias("Default_Handler")));
void BusFault_Handler(void)   __attribute__((weak, alias("Default_Handler")));
void UsageFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void SVC_Handler(void)        __attribute__((weak, alias("Default_Handler")));
void DebugMon_Handler(void)   __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler(void)     __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void)    __attribute__((weak, alias("Default_Handler")));
void TIM2_IRQHandler(void)    __attribute__((weak, alias("Default_Handler")));   /* real one is in main.c */

typedef void (*vector_t)(void);

/* The vector table: entry n is the address of the handler for exception/interrupt n.
 * Entries 0..15 are CPU exceptions; entry 16+k is peripheral interrupt number k.
 * TIM2 is interrupt number 28, so its entry is 16 + 28 = 44.
 * We only enable TIM2, so the table stops there (shorter = easier to read). */
__attribute__((section(".isr_vector"), used))
const vector_t vector_table[] = {
    [0]  = (vector_t)(&_estack),   /* initial stack pointer (not a function, but stored in the same table) */
    [1]  = Reset_Handler,
    [2]  = NMI_Handler,
    [3]  = HardFault_Handler,
    [4]  = MemManage_Handler,
    [5]  = BusFault_Handler,
    [6]  = UsageFault_Handler,
    [11] = SVC_Handler,
    [12] = DebugMon_Handler,
    [14] = PendSV_Handler,
    [15] = SysTick_Handler,
    [44] = TIM2_IRQHandler,
};

void Reset_Handler(void)
{
    /* Turn on the FPU before ANY other code, in case the compiler uses float registers. */
    SCB->CPACR |= (3UL << 20) | (3UL << 22);
    __DSB();
    __ISB();

    /* Copy initial values of global variables from flash to RAM. */
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }
    /* Zero the uninitialised globals. */
    for (dst = &_sbss; dst < &_ebss; dst++) {
        *dst = 0;
    }

    main();
    for (;;) { }                    /* main should never return */
}

void Default_Handler(void)
{
    for (;;) { }                    /* an unexpected interrupt/fault: stop here (a debugger shows where) */
}
