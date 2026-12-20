#ifndef SENSORS_H
#define SENSORS_H
float sensors_speed_rpm(void);    /* motor speed in rpm                      */
float sensors_current_a(void);    /* motor current in amps                   */
void  sensors_init(void);         /* sets up the ADC when USE_HW_ADC is defined */
void  sensors_sim_log(float setpoint_rpm, int fault_latched);  /* simulation CSV log */
#endif
