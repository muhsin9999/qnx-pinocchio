#!/usr/bin/env python3
"""Compare pin-smoke's QNX output with the official Pinocchio 3.9.0 on Linux.

Runs the same computations as src/pin_smoke.cpp (same robot, same fixed
inputs) with the `pin` package from PyPI and compares every number.

    .venv/bin/python tools/parity.py <robot.urdf> <qnx-console-log-or-output> [frame]
Exit 0 when the largest relative difference is below 1e-12.
"""
import math
import re
import sys

import numpy as np
import pinocchio as pin


def parse(path):
    out = {}
    for line in open(path, errors="replace"):
        line = line.strip().replace("\r", "")
        m = re.match(r"^(Q|TAU|DDQ|EE_POS) (.*)$", line)
        if m:
            out[m.group(1)] = np.array([float(x) for x in m.group(2).split()])
        m = re.match(r"^PIN-SMOKE OK frame (\S+)", line)
        if m:
            out["frame"] = m.group(1)
    return out


def main():
    urdf, log = sys.argv[1], sys.argv[2]
    qnx = parse(log)
    model = pin.buildModelFromUrdf(urdf)
    data = model.createData()
    q = np.array([0.5 * math.sin(1.0 + i) for i in range(model.nq)])
    v = np.array([0.3 * math.cos(2.0 + i) for i in range(model.nv)])
    a = np.array([0.2 * math.sin(3.0 + 2.0 * i) for i in range(model.nv)])
    q = np.minimum(np.maximum(q, model.lowerPositionLimit), model.upperPositionLimit)
    frame = sys.argv[3] if len(sys.argv) > 3 else qnx.get("frame", model.frames[len(model.frames) - 1].name)

    linux = {"Q": q, "TAU": pin.rnea(model, data, q, v, a).copy(),
             "DDQ": pin.aba(model, data, q, v, np.ones(model.nv)).copy()}
    pin.framesForwardKinematics(model, data, q)
    linux["EE_POS"] = data.oMf[model.getFrameId(frame)].translation.copy()

    worst = 0.0
    print(f"robot {model.name}, frame {frame}, Linux pinocchio {pin.__version__}")
    for k in ("Q", "TAU", "DDQ", "EE_POS"):
        if k not in qnx:
            print(f"{k}: MISSING from QNX output")
            return 1
        rel = np.max(np.abs(qnx[k] - linux[k]) / np.maximum(np.abs(linux[k]), 1e-12))
        worst = max(worst, rel)
        print(f"{k:7s} n={len(linux[k]):2d}  max relative difference {rel:.2e}")
    ok = worst < 1e-12
    print(f"PARITY {'PASS' if ok else 'FAIL'} (worst {worst:.2e}, limit 1e-12)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
