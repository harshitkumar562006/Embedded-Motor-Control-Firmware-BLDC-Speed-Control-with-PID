/* sensors.c - where the control loop gets its measurements from.
 *
 * SIMULATION (default): speed and current are read from the plant peripheral.
 * REAL HARDWARE PATH (-DUSE_HW_ADC): the current comes from ADC1 (adc.c).
 * Speed on real hardware would come from Hall sensors or an encoder, which this
 * project does not implement, so speed always comes from the plant. */
#include "config.h"
#include "sensor_scale.h"
#include "sim_plant.h"
#include "sensors.h"
#ifdef USE_HW_ADC
#include "adc.h"
#endif

void sensors_init(void)
{
#ifdef USE_HW_ADC
    adc_init();
#endif
}

float sensors_speed_rpm(void)
{
    return (float)PLANT->SPEED_X10 * SPEED_LSB_RPM;        /* counts -> rpm */
}

float sensors_current_a(void)
{
#ifdef USE_HW_ADC
    uint16_t raw = adc_read_raw();                          /* real ADC conversion */
#else
    uint16_t raw = (uint16_t)PLANT->CURRENT_RAW;            /* plant fakes the ADC counts */
#endif
    return sensor_counts_to_amps(raw);                      /* same scaling in both paths */
}

void sensors_sim_log(float setpoint_rpm, int fault_latched)
{
    PLANT->LOG_SETPOINT = (uint32_t)setpoint_rpm;
    PLANT->LOG_STATUS   = fault_latched ? 1u : 0u;          /* this write makes the plant log a row */
}
