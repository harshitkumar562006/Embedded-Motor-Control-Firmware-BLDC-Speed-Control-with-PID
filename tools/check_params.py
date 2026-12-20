"""check_params.py - makes sure every copy of the motor / controller numbers agrees.

The numbers live in several languages (C header, C model, Python x2, MATLAB).
This script reads them all and fails if any copy differs.   Run:  python3 tools/check_params.py
"""
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def read(rel):
    with open(os.path.join(ROOT, rel)) as f:
        return f.read()


def num(s):
    return float(s.rstrip("fF"))


def grep_all(text, pattern):
    return {m.group(1): num(m.group(2)) for m in re.finditer(pattern, text, re.M)}


cfg = grep_all(read("src/config.h"), r"^#define\s+(\w+)\s+([0-9.eE+-]+f?)u?L?\b")
mot_c = grep_all(read("host_test/motor_model.h"), r"^#define\s+M_(\w+)\s+([0-9.eE+-]+)")
mot_py = grep_all(read("simulink/ref_sim.py"), r"^([A-Z_]+)\s*=\s*([0-9.eE+-]+)")
plant = grep_all(read("renode/plant.py"), r"^([A-Z_0-9]+)\s*=\s*([0-9.eE+-]+)")
mat = grep_all(read("simulink/build_model.m"), r"^(\w+)\s*=\s*([0-9.eE+-]+);")

# name in each file -> canonical name
checks = []
for c, name in (("VDC", "Vdc"), ("R", "R"), ("L", "L"), ("KE", "Ke"), ("KT", "Kt"), ("J", "J"), ("B", "B")):
    checks.append((c, {"host_test/motor_model.h": mot_c.get(c), "simulink/ref_sim.py": mot_py.get(c),
                       "renode/plant.py": plant.get(c), "simulink/build_model.m": mat.get(name)}))
for py, cfgname, mname in (("TS", "CONTROL_DT_S", "Ts"), ("KP", "PID_KP", "Kp"), ("KI", "PID_KI", "Ki"), ("KD", "PID_KD", "Kd")):
    checks.append((py, {"src/config.h": cfg.get(cfgname), "simulink/ref_sim.py": mot_py.get(py),
                        "simulink/build_model.m": mat.get(mname)}))
checks.append(("SENSOR: ADC zero / counts per A / speed LSB", {
    "src/config.h": (cfg.get("ADC_ZERO_COUNTS"), cfg.get("ADC_COUNTS_PER_AMP"), cfg.get("SPEED_LSB_RPM")),
    "renode/plant.py": (plant.get("ADC_ZERO_COUNTS"), plant.get("ADC_COUNTS_PER_AMP"), plant.get("SPEED_LSB_RPM"))}))

bad = 0
for name, vals in checks:
    distinct = set(vals.values())
    ok = None not in distinct and len(distinct) == 1
    print("%-45s %s  %s" % (name, "OK  " if ok else "FAIL", vals))
    bad += 0 if ok else 1
print("\nAll parameter copies agree." if bad == 0 else "\n%d parameter mismatch(es)!" % bad)
sys.exit(1 if bad else 0)
