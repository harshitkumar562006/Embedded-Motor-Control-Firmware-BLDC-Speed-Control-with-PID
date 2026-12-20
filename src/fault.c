/* fault.c - over-current latch.
 * "Latch" = once tripped, the fault STAYS set even if the current goes back to
 * normal.  Only an explicit fault_clear() removes it. */
#include "fault.h"

void fault_init(fault_t *f)
{
    f->code = FAULT_NONE;
    f->trip_current_a = 0.0f;
}

void fault_check_current(fault_t *f, float current_a, float limit_a)
{
    if (f->code != FAULT_NONE) {
        return;                              /* already latched: nothing to do */
    }
    float mag = current_a;                   /* absolute value (no libm needed) */
    if (mag < 0.0f) { mag = -mag; }
    if (mag > limit_a) {
        f->code = FAULT_OVERCURRENT;         /* latch */
        f->trip_current_a = current_a;       /* remember what we saw */
    }
}

int fault_is_latched(const fault_t *f)
{
    return f->code != FAULT_NONE;
}

void fault_clear(fault_t *f)
{
    f->code = FAULT_NONE;
    f->trip_current_a = 0.0f;
}
