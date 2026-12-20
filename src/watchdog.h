#ifndef WATCHDOG_H
#define WATCHDOG_H
void watchdog_init(void);   /* start the independent watchdog (cannot be stopped afterwards) */
void watchdog_kick(void);   /* "I am alive": restart the countdown */
#endif
