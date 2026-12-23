"""Score a Bob V3 policy against the classical controller alone, tool by tool, on seeds the training never saw.

    python eval.py runs/crab/policy.npz              # both, on a level lawn and on the full training lawn
Per tool: falls, walking speed error, how far the tool's working end is from where it was asked, time each joint type spends
over its continuous rating, and rms / peak torque. Also the closest approach between limbs (collision check).
"""
import argparse
import json
import pathlib
import sys

import mujoco
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import crab_env as C        # noqa: E402
import model as M           # noqa: E402


class Policy:
    """rl/policy.py's network, run on a batch."""

    def __init__(self, path):
        z = np.load(path)
        n = sum(k.startswith("w") for k in z.files)
        self.L = [(z[f"w{i}"], z[f"b{i}"]) for i in range(n)]
        self.mean, self.std, self.clip = z["obs_mean"], np.sqrt(z["obs_var"] + 1e-8), float(z["clip_obs"])

    def __call__(self, o):
        x = np.clip((o - self.mean) / self.std, -self.clip, self.clip)
        for i, (w, b) in enumerate(self.L):
            x = x @ w.T + b
            if i < len(self.L) - 1:
                x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))
        return np.clip(x, -1, 1)


def limb_gaps(e, i):
    """Smallest distance (m) between any two neighbouring limbs, from their collision capsules."""
    m, d = e.m[i], e.d[i]
    g = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n)
    best = 1.0
    for a, b in (("FL", "ML"), ("ML", "RL"), ("FR", "MR"), ("MR", "RR"), ("AL", "AR"), ("AL", "FL"), ("AR", "FR"), ("AL", "FR"), ("AR", "FL")):
        for u in "cft":
            for v in "cft":
                if {a, b} == {"AL", "AR"} and u == v == "c":
                    continue
                best = min(best, mujoco.mj_geomDistance(m, d, g(f"{a}_{u}"), g(f"{b}_{v}"), 1.0, None))
    return best


def run(pol, level, n=8, seconds=20, seed=9001, tools=C.TOOLS):
    e = C.CrabEnv(n * len(tools), tools=tools, level=level, pushes=level > 0, forces=True, seed=seed)
    C.EPISODE = seconds
    o = e.reset()
    N = e.num_envs
    steps = int(seconds / C.DT) - 1
    alive = np.ones(N, bool)
    v, h, over, sq, pk, gap = [], [], 0, 0, 0, np.ones(N)
    for s in range(steps):
        a = pol(o) if pol else np.zeros((N, 24))
        o, r, d, info = e.step(a)
        alive &= ~e.fell
        if s < 75:
            continue
        w = alive[:, None]
        v.append(np.where(alive, np.linalg.norm(e.cmd[:, :2] - e.vf[:, :2], axis=1), np.nan))
        h.append(np.where(alive & e.held, e.head_err, np.nan))
        t = np.abs(e.tau)
        over, sq, pk = over + (t > C.RATED) * w, sq + t ** 2 * w, np.maximum(pk, t * w)
        if s % 25 == 0:
            for i in np.flatnonzero(alive):
                gap[i] = min(gap[i], limb_gaps(e, i))
    k = len(v)
    out = {}
    for t, name in enumerate(tools):
        q = e.tool == C.TOOLS.index(name)
        J = lambda x: x[q].reshape(-1, 8, 3)
        rms = np.sqrt(J(sq) / k)
        out[name] = dict(robots=int(q.sum()), falls=int((~alive[q]).sum()), speed_err=round(float(np.nanmean(np.array(v)[:, q])), 3),
                         head_err_cm=round(float(np.nanmean(np.array(h)[:, q]) * 100), 1) if name not in ("none", "mower") else None,
                         head_err_p95_cm=round(float(np.nanpercentile(np.array(h)[:, q], 95) * 100), 1) if name not in ("none", "mower") else None,
                         over_rated_pct=[round(float(x) * 100, 1) for x in (J(over) / k).mean((0, 1))],
                         leg_rms=[round(float(x), 1) for x in rms[:, :6].max(1).mean(0)], arm_rms=[round(float(x), 1) for x in rms[:, 6:].max(1).mean(0)],
                         peak=[round(float(x), 1) for x in J(pk).max((0, 1))], min_gap_mm=round(float(gap[q].min()) * 1000))
    e.close()
    return out


def show(title, r):
    print(f"\n{title}\n{'tool':9s} falls  speed err  tool-end err (p95) cm  over rating yaw/pitch/knee %  worst leg rms   worst arm rms    peak           gap mm")
    for t, x in r.items():
        he = f"{x['head_err_cm']:5.1f} ({x['head_err_p95_cm']:.1f})" if x["head_err_cm"] is not None else "     -     "
        print(f"{t:9s} {x['falls']}/{x['robots']}    {x['speed_err']:.3f}      {he:18s} {str(x['over_rated_pct']):28s} {str(x['leg_rms']):17s} "
              f"{str(x['arm_rms']):17s} {str(x['peak']):19s} {x['min_gap_mm']}")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("policy", nargs="?")
    p.add_argument("--robots", type=int, default=8, help="per tool")
    p.add_argument("--json")
    a = p.parse_args()
    res = {}
    for lv, tag in ((0.0, "level lawn, no shoves"), (1.0, "bumps to 40 mm, slopes to 12 deg, shoves")):
        for nm, pol in (("classical", None), ("policy", Policy(a.policy) if a.policy else None)):
            if nm == "policy" and pol is None:
                continue
            res[f"{nm}, {tag}"] = r = run(pol, lv, a.robots)
            show(f"{nm}: {tag}", r)
    if a.json:
        pathlib.Path(a.json).write_text(json.dumps(res, indent=1))
