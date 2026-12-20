/* motor_model.h - DC-equivalent model of a BLDC motor + averaged inverter.
 *
 *   L di/dt = Vdc*duty - R*i - Ke*w
 *   J dw/dt = Kt*i - B*w - Tload
 *
 * The SAME numbers are used in simulink/build_model.m, simulink/ref_sim.py and
 * renode/plant.py.  tools/check_params.py checks that they agree. */
#ifndef MOTOR_MODEL_H
#define MOTOR_MODEL_H

#define M_VDC   24.0      /* V      DC bus voltage                            */
#define M_R     1.2       /* ohm    winding resistance (line-to-line)         */
#define M_L     1.0e-3    /* H      winding inductance (line-to-line)         */
#define M_KE    0.05      /* V*s/rad back-EMF constant                        */
#define M_KT    0.05      /* N*m/A  torque constant                           */
#define M_J     2.0e-4    /* kg*m^2 rotor + load inertia                      */
#define M_B     1.0e-4    /* N*m*s/rad viscous friction                       */

typedef struct {
    double i;        /* current, A            */
    double w;        /* speed, rad/s          */
    double t_load;   /* extra load torque, N*m */
    int    stalled;  /* 1 = rotor locked (w forced to 0) */
} motor_t;

void   motor_init(motor_t *m);
/* Advance the motor by dt seconds with a constant duty (zero-order hold). RK4 inside. */
void   motor_advance(motor_t *m, double duty, double dt);
double motor_speed_rpm(const motor_t *m);

#endif
