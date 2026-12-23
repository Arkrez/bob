"""Does the policy cope with tool lengths it never trained on? Shorter and longer hedge trimmers, and the pole saw run out.

    python lengths.py policies/crab_tools.npz
"""
import sys

import numpy as np

import crab_env as C
import eval as V
import kin
import poses

BASE = {t: dict(poses.P.TOOLS[t]) for t in ("hedge", "polesaw")}
CASES = [("hedge", "20 in bar (shorter)", -0.15, -0.3, -0.03), ("hedge", "26 in bar (trained)", 0, 0, 0), ("hedge", "30 in bar (longer)", 0.10, 0.3, 0.03),
         ("polesaw", "2.33 m (trained)", 0, 0, 0), ("polesaw", "2.92 m, run out", 0.59, 0, 0.15)]
pol = V.Policy(sys.argv[1])
for t, label, dL, dm, dc in CASES:           # changes in length (m), mass (kg) and balance point (m): ESTIMATES
    poses.P.TOOLS[t].update(length=BASE[t]["length"] + dL, mass=BASE[t]["mass"] + dm, com=BASE[t]["com"] + dc)
    p, _, up = poses.sample(t, 200_000)
    C.POSES[t], C.POSES[t + "_elbows"] = p[:3000], np.array(up)
    rear, d = kin.shaft(p)
    z = (rear + d * poses.head_offset(t))[:, 2] + poses.hips(t)
    r = V.run(pol, 1.0, n=8, seconds=12, tools=[t])[t]
    print(f"{t:8s} {label:22s} reaches {z.min():.2f} to {z.max():.2f} m | falls {r['falls']}/8 | tool-end error {r['head_err_cm']} cm (95 %: {r['head_err_p95_cm']}) | arm rms {r['arm_rms']}")
