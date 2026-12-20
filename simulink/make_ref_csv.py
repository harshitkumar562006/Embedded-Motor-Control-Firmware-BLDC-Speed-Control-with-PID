"""Writes simulink/simulink_ref.csv from the PYTHON equivalent model (ref_sim.py).

IMPORTANT: this is NOT Simulink output.  It is used because MATLAB was not available
when the project was built.  Running simulink/build_model.m in MATLAB overwrites
simulink_ref.csv with real Simulink output (same columns, same parameters).
"""
import csv
import os
import ref_sim as m

here = os.path.dirname(os.path.abspath(__file__))
rows = m.simulate(t_end=2.0)
with open(os.path.join(here, "simulink_ref.csv"), "w", newline="") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(["t_s", "setpoint_rpm", "speed_rpm", "current_A", "duty"])
    for t, sp, spd, cur, duty in rows:
        w.writerow(["%.4f" % t, "%.1f" % sp, "%.4f" % spd, "%.5f" % cur, "%.5f" % duty])
print("wrote simulink_ref.csv (source: Python equivalent), rows:", len(rows))
