"""compare.py - compare the Renode closed-loop run with the Simulink reference.

Reads   simulink/simulink_ref.csv     (Simulink or, by default, its Python equivalent)
        results/renode_raw_nominal.csv (written by renode/plant.py)
        results/renode_raw_stall.csv   (optional, over-current demo)
Writes  results/compare.png, results/fault_demo.png, results/metrics.txt
Prints  rise time (10-90 %), overshoot, settling time (2 % band) for both set-point steps.

Run from the project root:   python3 analysis/compare.py
"""
import csv
import os
import sys

import matplotlib
matplotlib.use("Agg")                      # no window needed
import matplotlib.pyplot as plt
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REF_CSV = os.path.join(ROOT, "simulink", "simulink_ref.csv")
RENODE_CSV = os.path.join(ROOT, "results", "renode_raw_nominal.csv")
STALL_CSV = os.path.join(ROOT, "results", "renode_raw_stall.csv")
OC_LIMIT_A = 15.0                          # same as OC_LIMIT_A in src/config.h


def load(path):
    """Read a CSV into a dict of numpy arrays keyed by column name."""
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0].keys()}


def step_metrics(t, y, t0, t1, y0, y1, band=0.02):
    """Rise time (10-90 %), overshoot (%), settling time (s, 2 % band) of a step at t0."""
    m = (t >= t0 - 1e-9) & (t < t1 - 1e-9)
    ts, ys = t[m], y[m]
    size = y1 - y0
    t10 = ts[np.argmax(ys >= y0 + 0.1 * size)]
    t90 = ts[np.argmax(ys >= y0 + 0.9 * size)]
    overshoot = max(0.0, (ys.max() - y1) / size * 100.0)
    outside = np.where(np.abs(ys - y1) > band * abs(size))[0]
    settle = (ts[outside[-1]] - t0 + 0.001) if len(outside) else 0.0
    return t90 - t10, overshoot, settle


def main():
    ref = load(REF_CSV)
    ren = load(RENODE_CSV)
    ren["t_s"] = ren["t_s"] - ren["t_s"][0]          # tick 0 of the firmware = t 0 (boot time removed)
    n = min(len(ref["t_s"]), len(ren["t_s"]))

    lines = []
    lines.append("Comparison: Renode closed loop (real firmware) vs reference model")
    lines.append("Reference CSV source: %s" % REF_CSV)
    lines.append("")
    lines.append("%-26s %10s %12s %12s" % ("", "rise 10-90", "overshoot", "settling 2%"))
    for name, d in (("reference (Simulink/Python)", ref), ("Renode (firmware)", ren)):
        for label, (t0, t1, y0, y1) in (("0->1000", (0.1, 1.0, 0, 1000)), ("1000->2000", (1.0, 2.0, 1000, 2000))):
            r, o, s = step_metrics(d["t_s"], d["speed_rpm"], t0, t1, y0, y1)
            lines.append("%-26s %10.3f s %10.2f %% %10.3f s   (step %s rpm)" % (name, r, o, s, label))
    dv = ren["speed_rpm"][:n] - ref["speed_rpm"][:n]
    di = ren["current_A"][:n] - ref["current_A"][:n]
    lines.append("")
    lines.append("speed difference   Renode - reference: max |d| = %.2f rpm, RMS = %.3f rpm" % (np.abs(dv).max(), np.sqrt((dv ** 2).mean())))
    lines.append("current difference Renode - reference: max |d| = %.3f A,  RMS = %.4f A" % (np.abs(di).max(), np.sqrt((di ** 2).mean())))
    lines.append("peak current: reference %.2f A, Renode %.2f A (limit %.1f A)" % (ref["current_A"].max(), ren["current_A"].max(), OC_LIMIT_A))
    text = "\n".join(lines)
    print(text)
    with open(os.path.join(ROOT, "results", "metrics.txt"), "w") as f:
        f.write(text + "\n")

    # ---- Plot 1: speed and current, reference vs Renode
    fig, ax = plt.subplots(3, 1, figsize=(9, 9), sharex=True)
    ax[0].plot(ref["t_s"], ref["setpoint_rpm"], "k--", lw=1, label="set-point")
    ax[0].plot(ref["t_s"], ref["speed_rpm"], "b-", lw=2.5, alpha=0.5, label="reference model (Simulink-equivalent)")
    ax[0].plot(ren["t_s"], ren["speed_rpm"], "r-", lw=1, label="Renode: real firmware + plant")
    ax[0].set_ylabel("speed [rpm]")
    ax[0].legend(loc="lower right")
    ax[0].set_title("BLDC speed control: Renode closed loop vs reference")
    ax[0].grid(alpha=0.3)
    ax[1].plot(ref["t_s"], ref["current_A"], "b-", lw=2.5, alpha=0.5, label="reference")
    ax[1].plot(ren["t_s"], ren["current_A"], "r-", lw=1, label="Renode")
    ax[1].axhline(OC_LIMIT_A, color="gray", ls=":", label="over-current limit")
    ax[1].set_ylabel("current [A]")
    ax[1].legend(loc="upper right")
    ax[1].grid(alpha=0.3)
    ax[2].plot(ren["t_s"][:n], dv, "m-", lw=1, label="speed: Renode - reference")
    ax[2].set_ylabel("difference [rpm]")
    ax[2].set_xlabel("time [s]")
    ax[2].legend(loc="upper right")
    ax[2].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(ROOT, "results", "compare.png"), dpi=130)
    print("wrote results/compare.png")

    # ---- Plot 2: over-current fault demo (if that run exists)
    if os.path.exists(STALL_CSV):
        st = load(STALL_CSV)
        st["t_s"] = st["t_s"] - st["t_s"][0]
        fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
        ax[0].plot(st["t_s"], st["speed_rpm"], "r-", label="speed")
        ax[0].plot(st["t_s"], st["setpoint_rpm"], "k--", lw=1, label="set-point")
        ax[0].set_ylabel("speed [rpm]")
        ax[0].legend(loc="lower right")
        ax[0].set_title("Over-current protection demo (Renode): stall 1.5-1.8 s, reset button at 2.0 s")
        ax[1].plot(st["t_s"], st["current_A"], "r-", label="current")
        ax[1].axhline(OC_LIMIT_A, color="gray", ls=":", label="limit %.0f A" % OC_LIMIT_A)
        ax[1].set_ylabel("current [A]")
        ax[1].legend(loc="upper right")
        ax[2].plot(st["t_s"], st["duty"], "g-", label="PWM duty (logged)")
        ax[2].plot(st["t_s"], st["fault"] * 0.5, "k-", lw=2, label="fault latched (0.5 = yes)")
        ax[2].plot(st["t_s"], st["stall"] * 0.25, "orange", lw=2, label="stall injected (0.25 = yes)")
        ax[2].set_ylabel("duty / flags")
        ax[2].set_xlabel("time [s]")
        ax[2].legend(loc="upper right")
        for a in ax:
            a.grid(alpha=0.3)
            for tt, c in ((1.5, "orange"), (1.8, "orange"), (2.0, "blue")):
                a.axvline(tt, color=c, ls=":", lw=1)
        fig.tight_layout()
        fig.savefig(os.path.join(ROOT, "results", "fault_demo.png"), dpi=130)
        print("wrote results/fault_demo.png")


if __name__ == "__main__":
    sys.exit(main())
