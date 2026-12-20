# plant.py - the simulated motor, as a Renode "Python peripheral" at 0x50000000.
#
# Renode runs this script (IronPython 2.7: so print is a statement, / on ints is integer
# division, no f-strings) EVERY time the firmware reads or writes one of the registers.
#
# What it models: the same DC-equivalent motor as host_test/motor_model.c and
# simulink/ref_sim.py (AVERAGED model, not a three-phase switching model):
#     L di/dt = Vdc*duty - R*i - Ke*w
#     J dw/dt = Kt*i - B*w - Tload
# The motor is "lazy-stepped": whenever the firmware touches a register, we first
# integrate the equations from the time of the previous access up to the current
# Renode virtual time.  The PWM duty is read from the firmware's real TIM1 registers.
#
# Register map (offsets in bytes) - must match src/sim_plant.h:
#   0x00 R    SPEED_X10    speed in 0.1 rpm units (signed)
#   0x04 R    CURRENT_RAW  current as 12-bit ADC counts (2048 = 0 A, 102.4 counts per A)
#   0x08 R/W  CTRL         bit0 = STALL (rotor locked)
#   0x0C R/W  LOAD_MNM     extra load torque, mN*m
#   0x10 W    LOG_SETPOINT set-point (rpm), only for the CSV log
#   0x14 W    LOG_STATUS   bit0 = fault latched; the write appends one row to the CSV log
import math
import os

# ---- Motor parameters (must match host_test/motor_model.h, simulink/ref_sim.py, build_model.m)
VDC = 24.0      # V
R   = 1.2       # ohm
L   = 1.0e-3    # H
KE  = 0.05      # V*s/rad
KT  = 0.05      # N*m/A
J   = 2.0e-4    # kg*m^2
B   = 1.0e-4    # N*m*s/rad

# ---- Sensor scaling (must match src/config.h)
SPEED_LSB_RPM      = 0.1
ADC_ZERO_COUNTS    = 2048.0
ADC_COUNTS_PER_AMP = 102.4

# ---- TIM1 registers that the plant reads to find the PWM duty
TIM1_CR1  = 0x40010000
TIM1_CCER = 0x40010020
TIM1_ARR  = 0x4001002C
TIM1_CCR1 = 0x40010034

MAX_STEP_S = 50e-6      # RK4 step size limit
RAD_S_TO_RPM = 60.0 / (2.0 * math.pi)


def read_duty(bus):
    """Duty = CCR1 / (ARR+1) when TIM1 is running with channel 1 enabled."""
    cr1  = bus.ReadDoubleWord(TIM1_CR1)
    ccer = bus.ReadDoubleWord(TIM1_CCER)
    # NOTE: Renode's TIM1 model does not keep the MOE bit (BDTR), so MOE is not checked here.
    if (cr1 & 1) == 0 or (ccer & 1) == 0:
        return 0.0                      # timer stopped / channel off -> no voltage
    arr  = bus.ReadDoubleWord(TIM1_ARR)
    ccr1 = bus.ReadDoubleWord(TIM1_CCR1)
    d = float(ccr1) / float(arr + 1)
    return min(max(d, 0.0), 1.0)


def deriv(i, w, duty, tload, stall):
    di = (VDC * duty - R * i - KE * w) / L
    if stall:
        dw = 0.0
    else:
        dw = (KT * i - B * w - tload) / J
    return di, dw


def advance(machine):
    """Integrate the motor from the last access time up to now (RK4, duty held constant)."""
    now = machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds
    dt = now - S['t']
    if dt <= 0.0:
        return
    S['t'] = now
    duty = read_duty(machine.SystemBus)
    S['duty'] = duty
    tload = S['load_mnm'] * 1e-3
    stall = S['stall']
    n = int(math.ceil(dt / MAX_STEP_S))
    h = dt / n
    i = S['i']
    w = S['w']
    for k in range(n):
        k1i, k1w = deriv(i, w, duty, tload, stall)
        k2i, k2w = deriv(i + 0.5 * h * k1i, w + 0.5 * h * k1w, duty, tload, stall)
        k3i, k3w = deriv(i + 0.5 * h * k2i, w + 0.5 * h * k2w, duty, tload, stall)
        k4i, k4w = deriv(i + h * k3i, w + h * k3w, duty, tload, stall)
        i += h / 6.0 * (k1i + 2 * k2i + 2 * k3i + k4i)
        w += h / 6.0 * (k1w + 2 * k2w + 2 * k3w + k4w)
        if stall:
            w = 0.0                     # a locked rotor does not move
    S['i'] = i
    S['w'] = w


def log_row():
    if S['log'] is None:
        path = os.environ.get('BLDC_LOG', 'results/renode_log.csv')
        S['log'] = open(path, 'w')
        S['log'].write('t_s,setpoint_rpm,speed_rpm,current_A,duty,fault,stall\n')
    S['log'].write('%.6f,%d,%.4f,%.5f,%.5f,%d,%d\n' % (
        S['t'], S['setpoint'], S['w'] * RAD_S_TO_RPM, S['i'], S['duty'], S['fault'], S['stall']))
    S['log'].flush()


if request.IsInit:
    # State of the plant (a dict, so the functions above can change it without "global").
    S = {'t': 0.0, 'i': 0.0, 'w': 0.0, 'duty': 0.0, 'load_mnm': 0, 'stall': 0,
         'setpoint': 0, 'fault': 0, 'log': None}

elif request.IsRead:
    advance(self.GetMachine())
    off = request.Offset
    if off == 0x00:
        v = int(round(S['w'] * RAD_S_TO_RPM / SPEED_LSB_RPM))
        request.Value = v & 0xFFFFFFFF                      # 32-bit two's complement
    elif off == 0x04:
        c = int(ADC_ZERO_COUNTS + S['i'] * ADC_COUNTS_PER_AMP + 0.5)
        request.Value = min(max(c, 0), 4095)               # the ADC saturates at its ends
    elif off == 0x08:
        request.Value = S['stall']
    elif off == 0x0C:
        request.Value = S['load_mnm']
    else:
        request.Value = 0

elif request.IsWrite:
    advance(self.GetMachine())          # bring the motor up to date BEFORE changing anything
    off = request.Offset
    val = request.Value
    if off == 0x08:
        S['stall'] = val & 1
    elif off == 0x0C:
        S['load_mnm'] = val
    elif off == 0x10:
        S['setpoint'] = val
    elif off == 0x14:
        S['fault'] = val & 1
        log_row()
