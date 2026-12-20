/* sim_plant.h - registers of the SIMULATED motor ("plant") peripheral.
 *
 * This peripheral exists ONLY in Renode (renode/plant.py).  It is not part of the
 * STM32F407.  It sits at 0x50070000, an address with no real peripheral on this chip.
 *
 * How the plant "sees" the firmware: it reads the real TIM1 registers (CCR1, ARR, ...)
 * to find the PWM duty, so pwm_set_duty() really drives the motor model.
 * How the firmware "sees" the plant: it reads the registers below. */
#ifndef SIM_PLANT_H
#define SIM_PLANT_H

#include <stdint.h>

#define PLANT_BASE        0x50070000UL

typedef struct {
    volatile int32_t  SPEED_X10;     /* 0x00 R   motor speed, units of 0.1 rpm (signed)          */
    volatile uint32_t CURRENT_RAW;   /* 0x04 R   motor current as 12-bit "ADC counts"            */
    volatile uint32_t CTRL;          /* 0x08 R/W bit0 = STALL: rotor is locked (fault injection) */
    volatile uint32_t LOAD_MNM;      /* 0x0C R/W extra load torque in milli-newton-metre         */
    volatile uint32_t LOG_SETPOINT;  /* 0x10 W   set-point in rpm, for the CSV log only          */
    volatile uint32_t LOG_STATUS;    /* 0x14 W   bit0 = fault latched. Writing it makes the plant
                                                 append one row to its CSV log                    */
} plant_regs_t;

#define PLANT ((plant_regs_t *)PLANT_BASE)

#define PLANT_CTRL_STALL  (1UL << 0)

#endif
