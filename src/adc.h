#ifndef ADC_H
#define ADC_H
#include <stdint.h>
/* HARDWARE-PATH driver: ADC1 channel 1 (pin PA1) reads the shunt-amplifier output.
 * Only compiled into the control loop when USE_HW_ADC is defined (see sensors.c).
 * In the Renode simulation the current comes from the plant model instead. */
void     adc_init(void);
uint16_t adc_read_raw(void);   /* one blocking 12-bit conversion, 0..4095 (0 on time-out) */
#endif
