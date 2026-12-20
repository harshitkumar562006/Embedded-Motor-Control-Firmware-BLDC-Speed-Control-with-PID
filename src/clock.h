#ifndef CLOCK_H
#define CLOCK_H
/* Switch the CPU from the 16 MHz internal oscillator to 168 MHz (8 MHz crystal + PLL).
 * Also turns on the floating-point unit.  Returns 0 on success, -1 if the crystal
 * or PLL did not start (the CPU then stays on the slow internal clock). */
int clock_init(void);
#endif
