/* fault.h - latching over-current protection (pure logic, no hardware). */
#ifndef FAULT_H
#define FAULT_H

typedef enum {
    FAULT_NONE = 0,
    FAULT_OVERCURRENT = 1
} fault_code_t;

typedef struct {
    fault_code_t code;       /* FAULT_NONE or the reason for the trip   */
    float trip_current_a;    /* the current reading that caused the trip */
} fault_t;

void fault_init(fault_t *f);
/* Call every control tick.  Latches FAULT_OVERCURRENT if |current| > limit. */
void fault_check_current(fault_t *f, float current_a, float limit_a);
int  fault_is_latched(const fault_t *f);
/* The ONLY way to clear a fault.  Must be called on purpose (button press). */
void fault_clear(fault_t *f);

#endif
