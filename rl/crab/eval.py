"""Score a policy against the footstep plan alone, on soil neither has seen, and work out the battery life.

    python eval.py policies/crab_walk.npz
"""
import argparse
import json
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import env   # noqa: E402
import model as M   # noqa: E402
from env import CrabEnv, DT   # noqa: E402

PACK_WH = 3 * 3.6 * 5.0            # three 21700 cells, 5000 mAh
USABLE = .80                       # stop before empty, and cells never quite give their label
TESTS = {"forward": (.10, 0, 0), "backward": (-.10, 0, 0), "sideways left": (0, .10, 0), "sideways right": (0, -.10, 0),
         "turn left": (0, 0, .6), "turn right": (0, 0, -.6), "curve": (.06, 0, .35), "stand": (0, 0, 0)}


class Policy:
    def __init__(self, path):
        d = dict(np.load(path))
        n = sum(k[0] == "w" for k in d)
        self.l = [(d[f"w{i}"], d[f"b{i}"]) for i in range(n)]
        self.m, self.s, self.c = d["obs_mean"], np.sqrt(d["obs_var"] + 1e-8), float(d["clip_obs"])

    def __call__(self, o):
        x = np.clip((o - self.m) / self.s, -self.c, self.c)
        for i, (w, b) in enumerate(self.l):
            x = x @ w.T + b
            if i < len(self.l) - 1:
                x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))
        return np.clip(x, -1, 1)


def hour(policy, seed=2024):
    """An hour of wandering as 60 one-minute walks: random commands, rough and sloping soil, bumps, 0-200 g of tool, worn and sagging servos."""
    env.EPISODE = 60.
    e = CrabEnv(60, seed=seed)
    o, falls, wh, dist, motor = e.reset(), 0, 0., 0., []
    tau2 = np.zeros((60, M.NJ))
    for _ in range(int(60 / DT)):
        e.step_async(policy(o) if policy else np.zeros((60, M.NJ)))
        o, _, _, _ = e.step_wait()
        falls += int(e.fell.sum())
        wh += watts(e.power).sum() * DT / 3600
        dist += np.hypot(e.vf[:, 0], e.vf[:, 1]).sum() * DT
        motor.append(e.power.mean())
        tau2 += e.tau ** 2 * DT / 60
    e.close()
    return dict(falls=falls, used_Wh=round(float(wh), 1), pack_left_Wh=round(PACK_WH * USABLE - float(wh), 1), walked_m=round(float(dist)), motor_W=round(float(np.mean(motor)), 1),
                hardest_servo_rms=round(float(np.sqrt(tau2.mean(0).max())), 2))


def watts(motor):
    return motor + (M.NJ + 8) * M.IDLE_SERVO + M.COMPUTER


def run(policy, command, robots=48, seconds=12., seed=999, **kw):
    e = CrabEnv(robots, seed=seed, command=command, **kw)
    o = e.reset()
    v, p, tau, lean, falls, fallen = [], [], [], [], 0, np.zeros(robots, bool)
    for k in range(int(seconds / DT)):
        e.step_async(policy(o) if policy else np.zeros((robots, M.NJ)))
        o, _, _, _ = e.step_wait()
        fallen |= e.fell
        if k * DT > 2:
            v.append(np.stack([e.vb[:, 0], e.vb[:, 1], e.w[:, 2]], 1))
            p.append(e.power)
            tau.append(e.tau ** 2)
            lean.append(np.degrees(np.arccos(np.clip(e.Rm[:, 2, 2], -1, 1))))
    e.close()
    v = np.mean(v, (0, 1))
    return dict(speed=[round(float(x), 3) for x in v], falls=int(fallen.sum()), robots=robots, motor_W=round(float(np.mean(p)), 1),
                total_W=round(float(watts(np.mean(p))), 1), worst_servo_rms=round(float(np.sqrt(np.mean(tau, (0, 1)).max())), 2), lean_deg=round(float(np.mean(lean)), 1))


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("policy")
    a.add_argument("--robots", type=int, default=48)
    a = a.parse_args()
    pol, out = Policy(a.policy), {}
    for name, c in TESTS.items():
        out[name] = {k: run(p, c, a.robots) for k, p in (("plan alone", None), ("trained", pol))}
        for k, r in out[name].items():
            print(f"{name:15s} {k:11s} asked {c} got {r['speed']} falls {r['falls']}/{r['robots']} motors {r['motor_W']} W, robot {r['total_W']} W, "
                  f"hardest servo {r['worst_servo_rms']} N.m rms, lean {r['lean_deg']} deg", flush=True)
    mean = {k: np.mean([out[n][k]["total_W"] for n in TESTS if n != "stand"]) for k in ("plan alone", "trained")}
    out["battery"] = dict(pack_Wh=PACK_WH, usable=USABLE, **{f"{k}: hours walking non-stop": round(PACK_WH * USABLE / w, 2) for k, w in mean.items()},
                          **{f"{k}: mean W": round(w, 1) for k, w in mean.items()})
    out["hour of rough wandering"] = {k: hour(p) for k, p in (("plan alone", None), ("trained", pol))}
    print(json.dumps({k: out[k] for k in ("battery", "hour of rough wandering")}, indent=1))
    pathlib.Path(a.policy).with_suffix(".json").write_text(json.dumps(out, indent=1))
