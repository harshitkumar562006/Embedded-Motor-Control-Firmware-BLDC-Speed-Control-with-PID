"""Simple grid-search tuner (Python stand-in for Simulink's PID tuner).

Goal: smallest settling time (2% band) such that
  overshoot < 5 %, peak current < 12 A (limit in firmware is 15 A), on BOTH steps.
Run:  python3 tune_pid.py
"""
import itertools
import ref_sim as m

KP_LIST = [0.0004, 0.0005, 0.0006, 0.0007, 0.0008]
KI_LIST = [0.005, 0.0075, 0.010, 0.0125, 0.015, 0.020, 0.025]
KD_LIST = [0.0, 0.000002, 0.000005]
I_LIMIT_DESIGN = 12.0
OS_LIMIT = 5.0

best = None
for kp, ki, kd in itertools.product(KP_LIST, KI_LIST, KD_LIST):
    rows = m.simulate(kp, ki, kd, t_end=2.0)
    try:
        r1, o1, s1 = m.step_metrics(rows, 0.1, 1.0, 0, 1000)
        r2, o2, s2 = m.step_metrics(rows, 1.0, 2.0, 1000, 2000)
    except StopIteration:
        continue
    ipk = max(r[3] for r in rows)
    ok = max(o1, o2) < OS_LIMIT and ipk < I_LIMIT_DESIGN
    score = max(s1, s2)
    print("kp=%.4f ki=%.4f kd=%.6f  os=%.2f/%.2f  settle=%.3f/%.3f  Ipk=%.1f %s"
          % (kp, ki, kd, o1, o2, s1, s2, ipk, "OK" if ok else ""))
    if ok and (best is None or score < best[0]):
        best = (score, kp, ki, kd)
print("\nBEST (min settling time):  kp=%g ki=%g kd=%g  settle=%.3f s" % (best[1], best[2], best[3], best[0]))
