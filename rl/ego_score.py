"""Score walking policies on the EGO-carrying Rocky-Bob at the real 6.0 V servo strength.

    python ego_score.py policies/rocky_walk.npz runs/ego_a/progress/policy_10M.npz ... [--seeds 6]

Per policy, on flat ground with randomised physics (ego_eval.run): forward at 0.15 and 0.30 m/s
(speed reached, falls, % of servo time pinned at stall, mechanical power and cost of transport),
turn in place at 0.4 rad/s, and 0.15 m/s on medium terrain with shoves (falls).
Cost of transport = mean positive mechanical power / (m g v): lower is more efficient.
"""

import argparse

import numpy as np

import ego_eval as ev
import env as envmod
from policy import NumpyPolicy

STRENGTH = 6.0 / 7.4
MODEL = ev.EGO_XML


def episode(policy, cmd, seed, level=0.0, pushes=False, steps=400, skip=100):
    e = ev.make_env(MODEL, STRENGTH, randomize=True, episode_seconds=steps / 50 + 1, command=cmd,
                    terrain_level=level, pushes=pushes)
    obs, _ = e.reset(seed=seed)
    mass = float(e.model.body_subtreemass[e.model.body("base_link").id])
    lim = e.model.actuator_forcerange[:, 1].copy()
    vx, wz, power, sat, fell = [], [], [], [], False
    for i in range(steps):
        obs, _, fell, _, info = e.step(policy(obs))
        f, v = e.data.actuator_force, e.data.actuator_velocity
        if i >= skip:
            vx.append(info["vel"][0])
            wz.append(info["yaw_rate"])
            power.append(np.maximum(f * v, 0).sum())
            sat.append(np.abs(f) >= 0.98 * lim)
        if fell:
            break
    return dict(vx=np.mean(vx) if vx else 0.0, wz=np.mean(wz) if wz else 0.0, power=np.mean(power) if power else 0.0,
                sat=100 * np.mean(sat) if sat else 100.0, fell=fell, mass=mass)


def stairs(policy, seed, level=1.0, secs=12.0, cmd=0.2):
    """A flight of ordinary stairs straight ahead (training's stair practice, no ledges; level 1 = risers
    2-5 cm), walked at at cmd m/s. Returns (fell, top of the flight reached?, height climbed in cm)."""
    envmod.STAIR_PRACTICE, envmod.EASIER_SHARE = 1.0, 0.0
    e = ev.make_env(MODEL, STRENGTH, randomize=True, episode_seconds=secs + 1, command=None, pushes=False)
    e.level, e.level_cap = level, max(level, getattr(e, "level_cap", level))
    e.set_tall_practice(False)
    obs, _ = e.reset(seed=seed)
    e.fixed_command = np.array([cmd, 0.0, 0.0])
    e.command = e.fixed_command.copy()
    x0, y0 = e.data.qpos[0], e.data.qpos[1]
    q = e.data.qpos[3:7]
    yaw = np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
    g0 = e.ground(x0, y0)
    top = max(e.ground(x0 + d * np.cos(yaw), y0 + d * np.sin(yaw)) for d in np.linspace(0, 3, 61)) - g0
    best, fell = 0.0, False
    for _ in range(int(secs / 0.02)):
        obs, _, fell, _, _ = e.step(policy(obs))
        best = max(best, e.ground(e.data.qpos[0], e.data.qpos[1]) - g0)
        if fell:
            break
    return fell, best >= 0.9 * top - 1e-3, 100 * best


def score(path, seeds):
    pol = NumpyPolicy(path)
    out = {}
    for v in (0.15, 0.30):
        rs = [episode(pol, (v, 0, 0), 500 + s) for s in range(seeds)]
        sp = np.mean([r["vx"] for r in rs])
        pw = np.mean([r["power"] for r in rs])
        out[f"fwd{v:.2f}"] = dict(speed=sp, falls=sum(r["fell"] for r in rs), sat=np.mean([r["sat"] for r in rs]),
                                  power=pw, cot=pw / (rs[0]["mass"] * 9.81 * max(sp, 0.01)))
    rs = [episode(pol, (0, 0, 0.4), 600 + s) for s in range(seeds)]
    out["turn"] = dict(rate=np.mean([r["wz"] for r in rs]), falls=sum(r["fell"] for r in rs))
    rs = [episode(pol, (-0.10, 0, 0), 650 + s) for s in range(seeds)]
    out["back"] = dict(speed=np.mean([r["vx"] for r in rs]), falls=sum(r["fell"] for r in rs))
    rs = [stairs(pol, 800 + s) for s in range(seeds)]
    out["stairs"] = dict(falls=sum(r[0] for r in rs), tops=sum(r[1] for r in rs), cm=np.mean([r[2] for r in rs]))
    rs = [episode(pol, (0.15, 0, 0), 700 + s, level=0.5, pushes=True, steps=500) for s in range(seeds)]
    out["rough"] = dict(falls=sum(r["fell"] for r in rs), speed=np.mean([r["vx"] for r in rs]))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("policies", nargs="+")
    ap.add_argument("--seeds", type=int, default=6)
    ap.add_argument("--volts", type=float, default=6.0,
                    help="servo supply: stall torque scales with voltage from the 7.4 V rating (2.45 N.m)")
    ap.add_argument("--model", help="another model file in rl/, e.g. rocky_bob_ego25.xml (2.5 Ah pack)")
    args = ap.parse_args()
    global MODEL, STRENGTH
    STRENGTH = args.volts / 7.4
    if args.model:
        MODEL = ev.HERE / args.model
    n = args.seeds
    print(f"{MODEL.name}, servos at {args.volts} V, {n} seeds per test")
    print("| policy | fwd 0.15: speed / falls / stall % / W / CoT | fwd 0.30: speed / falls / stall % / W / CoT "
          "| turn 0.4: rad/s / falls | back -0.10: speed / falls | stairs: tops / falls / cm | rough+shoves 0.15: falls |")
    print("|---|---|---|---|---|---|---|")
    for p in args.policies:
        r = score(p, n)
        a, b = r["fwd0.15"], r["fwd0.30"]
        print(f"| {p} | {a['speed']:.3f} / {a['falls']}/{n} / {a['sat']:.1f} / {a['power']:.1f} / {a['cot']:.2f} "
              f"| {b['speed']:.3f} / {b['falls']}/{n} / {b['sat']:.1f} / {b['power']:.1f} / {b['cot']:.2f} "
              f"| {r['turn']['rate']:.2f} / {r['turn']['falls']}/{n} | {r['back']['speed']:.3f} / {r['back']['falls']}/{n} "
              f"| {r['stairs']['tops']}/{n} / {r['stairs']['falls']}/{n} / {r['stairs']['cm']:.1f} "
              f"| {r['rough']['falls']}/{n} |", flush=True)


if __name__ == "__main__":
    main()
