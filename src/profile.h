#ifndef PROFILE_H
#define PROFILE_H
#include <stdint.h>

/* Control-loop timing, measured with the DWT cycle counter (CYCCNT) in the Cortex-M core. */
typedef struct {
    uint32_t last;      /* cycles used by the most recent control step */
    uint32_t max;       /* worst case since start                      */
    uint32_t sum;       /* sum of cycles in the current reporting window */
    uint32_t count;     /* number of steps in the current reporting window */
} profile_t;

void     profile_init(void);                 /* enable the cycle counter */
uint32_t profile_now(void);                  /* read the cycle counter   */
void     profile_record(profile_t *p, uint32_t cycles);

#endif
