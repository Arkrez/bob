"""Score LiPo walkers on every direction a PS4 stick can ask for: forward, back, crab left and right, turning.

    python move_score.py policies/rocky_walk.npz runs/strafe_w1/progress/policy_30M.npz ... [--seeds 6]

Flat ground, randomised physics, no shoves, 8 s per run (first 2 s ignored). Each cell is the speed made
good along the command (m/s; rad/s for the turn) and the share of the commanded speed that is, plus falls.
"cross" is the mean speed off the commanded line (m/s), so a crab that drifts forward shows up.
Back and side are at the PS4 teleop's full-stick speeds (ps4_teleop.WALK_BACK, SIDE). Then stairs
(keep_best.stairs: share of 8 staircases crossed, 1 try each) and 0.15 m/s on rough ground with shoves (falls).
"""

import argparse

import numpy as np

from env import RockyBobWalk
from keep_best import stairs
from policy import NumpyPolicy

TESTS = [("fwd 0.15", (0.15, 0, 0)), ("fwd 0.30", (0.30, 0, 0)), ("back 0.12", (-0.12, 0, 0)),
         ("left 0.10", (0, 0.10, 0)), ("right 0.10", (0, -0.10, 0)), ("diag 0.10", (0.07, 0.07, 0)),
         ("turn 0.6", (0, 0, 0.6))]


def episode(policy, cmd, seed, level=0.0, pushes=False, steps=400, skip=100):
    e = RockyBobWalk(randomize=True, episode_seconds=steps / 50 + 1, command=cmd, terrain_level=level, pushes=pushes)
    obs, _ = e.reset(seed=seed)
    v, w, fell = [], [], False
    for i in range(steps):
        obs, _, fell, _, info = e.step(policy(obs))
        if i >= skip:
            v.append(info["vel"][:2])
            w.append(info["yaw_rate"])
        if fell:
            break
    return (np.mean(v, 0) if v else np.zeros(2)), (np.mean(w) if w else 0.0), fell


def score(path, seeds):
    pol = NumpyPolicy(path)
    out = {}
    for name, cmd in TESTS:
        c = np.asarray(cmd, float)
        rs = [episode(pol, cmd, 900 + s) for s in range(seeds)]
        falls = sum(r[2] for r in rs)
        if name.startswith("turn"):
            got = float(np.mean([r[1] for r in rs]))
            out[name] = dict(got=got, share=got / c[2], cross=float(np.mean([np.linalg.norm(r[0]) for r in rs])), falls=falls)
        else:
            u = c[:2] / np.linalg.norm(c[:2])
            along = [float(r[0] @ u) for r in rs]
            cross = [abs(float(r[0] @ np.array([-u[1], u[0]]))) for r in rs]
            got = float(np.mean(along))
            out[name] = dict(got=got, share=got / np.linalg.norm(c[:2]), cross=float(np.mean(cross)), falls=falls)
    ok, taps, _, _ = stairs(pol, seeds=1)
    out["stairs"] = dict(ok=ok, taps=taps)
    rs = [episode(pol, (0.15, 0, 0), 700 + s, level=0.5, pushes=True, steps=500) for s in range(seeds)]
    out["rough"] = dict(falls=sum(r[2] for r in rs), got=float(np.mean([r[0][0] for r in rs])))
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("policies", nargs="+")
    p.add_argument("--seeds", type=int, default=6)
    args = p.parse_args()
    n = args.seeds
    print(f"{n} seeds per test; cells: speed along the command / share of it / cross-track / falls")
    print("| policy | " + " | ".join(t[0] for t in TESTS) + " | stairs crossed / taps | rough+shoves 0.15: speed / falls |")
    print("|---" * (len(TESTS) + 3) + "|")
    for path in args.policies:
        r = score(path, n)
        cells = [f"{r[t]['got']:+.3f} / {100 * r[t]['share']:.0f}% / {r[t]['cross']:.3f} / {r[t]['falls']}" for t, _ in TESTS]
        print(f"| {path} | " + " | ".join(cells) + f" | {100 * r['stairs']['ok']:.0f}% / {r['stairs']['taps']:.1f} "
              f"| {r['rough']['got']:.3f} / {r['rough']['falls']}/{n} |", flush=True)


if __name__ == "__main__":
    main()
