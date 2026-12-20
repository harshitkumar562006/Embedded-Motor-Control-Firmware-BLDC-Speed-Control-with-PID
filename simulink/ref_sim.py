"""Python equivalent of the Simulink model (same motor parameters, same PID structure).

This file is used to (a) tune the PID gains and (b) generate simulink_ref.csv
when MATLAB is not available.  It is NOT Simulink output.

Model: DC-equivalent of a BLDC motor driven by an averaged inverter.
    L di/dt = Vdc*duty - R*i - Ke*w
    J dw/dt = Kt*i - B*w - Tload
Controller: discrete PID at 1 kHz (zero-order hold), same equations as src/pid.c.
"""
import math

# ---- Motor / inverter parameters (must match src/config.h, plant.py, build_model.m)
VDC = 24.0      # V   DC bus
R   = 1.2       # ohm line-to-line winding resistance
L   = 1.0e-3    # H   line-to-line inductance
KE  = 0.05      # V*s/rad back-EMF constant
KT  = 0.05      # N*m/A torque constant
J   = 2.0e-4    # kg*m^2 rotor + load inertia
B   = 1.0e-4    # N*m*s/rad viscous friction

# ---- Controller parameters (must match src/config.h)
TS      = 1.0e-3   # s control period
KP      = 0.0006   # duty per rpm   (from tune_pid.py)
KI      = 0.0075   # duty per (rpm*s)
KD      = 2.0e-6   # duty*s per rpm
I_MAX   = 1.0      # integral clamp (duty)
OUT_MIN = 0.0
OUT_MAX = 1.0

RAD_S_TO_RPM = 60.0 / (2.0 * math.pi)


def setpoint(k):
    """Set-point for control tick k (k in milliseconds): 0 rpm, 1000 rpm at 0.1 s, 2000 rpm at 1.0 s."""
    if k >= 1000:
        return 2000.0
    if k >= 100:
        return 1000.0
    return 0.0


def motor_deriv(i, w, duty, tload):
    di = (VDC * duty - R * i - KE * w) / L
    dw = (KT * i - B * w - tload) / J
    return di, dw


def motor_advance(i, w, duty, tload, dt, substeps=20):
    """RK4 integration over dt with constant duty (zero-order hold)."""
    h = dt / substeps
    for _ in range(substeps):
        k1i, k1w = motor_deriv(i, w, duty, tload)
        k2i, k2w = motor_deriv(i + 0.5*h*k1i, w + 0.5*h*k1w, duty, tload)
        k3i, k3w = motor_deriv(i + 0.5*h*k2i, w + 0.5*h*k2w, duty, tload)
        k4i, k4w = motor_deriv(i + h*k3i, w + h*k3w, duty, tload)
        i += h/6.0 * (k1i + 2*k2i + 2*k3i + k4i)
        w += h/6.0 * (k1w + 2*k2w + 2*k3w + k4w)
    return i, w


def simulate(kp=KP, ki=KI, kd=KD, t_end=2.0):
    """Closed-loop run. Returns list of (t, sp_rpm, speed_rpm, current_A, duty)."""
    n = int(round(t_end / TS))
    i = w = 0.0
    integ = 0.0
    prev_meas = 0.0
    rows = []
    for k in range(n + 1):
        t = k * TS
        sp = setpoint(k)
        meas = w * RAD_S_TO_RPM
        # --- PID (same order of operations as src/pid.c)
        err = sp - meas
        integ += ki * err * TS
        integ = min(max(integ, 0.0), I_MAX)          # anti-windup clamp
        deriv = -kd * (meas - prev_meas) / TS          # derivative on measurement
        prev_meas = meas
        duty = kp * err + integ + deriv
        duty = min(max(duty, OUT_MIN), OUT_MAX)       # output saturation
        rows.append((t, sp, meas, i, duty))
        i, w = motor_advance(i, w, duty, 0.0, TS)
    return rows


def step_metrics(rows, t0, t1, y0, y1, band=0.02):
    """rise(10-90%), overshoot %, settling (2% band) for a step at t0 inside [t0,t1)."""
    seg = [(t, y) for (t, _, y, _, _) in rows if t0 <= t < t1]
    size = y1 - y0
    lo, hi = y0 + 0.1*size, y0 + 0.9*size
    t10 = next(t for t, y in seg if y >= lo)
    t90 = next(t for t, y in seg if y >= hi)
    peak = max(y for _, y in seg)
    os_pct = max(0.0, (peak - y1) / size * 100.0)
    settle = t0
    for t, y in seg:
        if abs(y - y1) > band * abs(size):
            settle = t
    return t90 - t10, os_pct, settle - t0 + TS


if __name__ == "__main__":
    rows = simulate()
    print("step1 rise/os/settle:", step_metrics(rows, 0.1, 1.0, 0, 1000))
    print("step2 rise/os/settle:", step_metrics(rows, 1.0, 2.0, 1000, 2000))
    print("peak current A:", max(r[3] for r in rows))
