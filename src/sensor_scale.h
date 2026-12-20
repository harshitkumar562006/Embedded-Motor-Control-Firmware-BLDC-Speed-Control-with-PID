/* sensor_scale.h - turn raw sensor numbers into physical units.
 * Header-only and hardware-free, so the PC host test can use it too. */
#ifndef SENSOR_SCALE_H
#define SENSOR_SCALE_H

#include <stdint.h>
#include "config.h"

/* 12-bit ADC counts (0..4095) -> amps. 2048 counts = 0 A. */
static inline float sensor_counts_to_amps(uint16_t counts)
{
    return ((float)counts - ADC_ZERO_COUNTS) / ADC_COUNTS_PER_AMP;
}

/* amps -> 12-bit ADC counts (used by the plant model / host test to fake the ADC). */
static inline uint16_t sensor_amps_to_counts(float amps)
{
    float c = ADC_ZERO_COUNTS + amps * ADC_COUNTS_PER_AMP + 0.5f; /* +0.5 = round */
    if (c < 0.0f)    { c = 0.0f; }       /* a real ADC saturates at its ends */
    if (c > 4095.0f) { c = 4095.0f; }
    return (uint16_t)c;
}

#endif
