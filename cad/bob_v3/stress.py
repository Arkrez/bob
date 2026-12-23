"""Stress test of every loaded Bob V3 part (linear FEA, quadratic tets).

    python stress.py            # all parts, 3 at a time -> stress.json
    python stress.py coxa       # one part, plus stress/<part>.npz for render.py

Loads start as a force on the foot (or the ball in the claw) and are carried to each part by statics, so every
bending and twisting moment is included. Bolted pieces are treated as one solid.
"""
import json
import pathlib
import subprocess
import sys

import numpy as np

import params as P
import parts as K

HERE = pathlib.Path(__file__).resolve().parent
ALU = dict(E=68900.0, nu=0.33)          # 6061-T6: yield 276 MPa, 97 MPa endures ~1e8 cycles or more
PETG = dict(E=2000.0, nu=0.38)          # printed PETG-CF, 25 MPa across layers is a cautious limit
FOOT = np.array([P.STAND_R, K.Y_TUBE, -P.STAND_H + P.FOOT_R])   # in the coxa frame, standing

# foot force (radial, sideways, up) in N, robot plus the heaviest hand tool = 50 kg
WALK = {"walk": (60, 60, 310)}                        # worst tripod foot (sizing.py) x 1.4, on a slope or pushing the mower
FALL = {"fall": (150, 150, 850)}                      # stumble: 1.7 x the whole robot on one foot
CASES = {**WALK, **FALL}


def ring(p, c, axis, r0, r1, at=None, tol=0.6):
    """Facet picker: radius r0..r1 around `axis` through c, optionally on the plane axis = at."""
    a = "xyz".index(axis)
    o = [i for i in range(3) if i != a]

    def f(x):
        r = np.hypot(x[o[0]] - c[o[0]], x[o[1]] - c[o[1]])
        ok = (r >= r0) & (r <= r1)
        return ok & (np.abs(x[a] - at) < tol) if at is not None else ok & (x[a] > p[0]) & (x[a] < p[1])
    return f


def to_knee(v, inverse=False):
    """Coxa frame -> tibia frame (x along the tube, standing pose: tube vertical)."""
    knee = np.array([P.STAND_R, 0, P.L_FEMUR * np.sin(np.radians(P.FEMUR_UP))])
    return knee, np.array([-v[2], v[1], v[0]])


def coxa():
    s = K.coxa()
    z1 = K.LUG_Z[1]
    fixed = {"top bearing": ring((z1 + 1.2, z1 + 8.5), (0, 0, 0), "z", 19.7, 20.3),
             "output bolts": ring(None, (0, 0, 0), "z", 9, 20, at=z1 + 5 + P.DECK + 1),
             "bottom bearing": ring((-z1 - 14.4, -z1 - 7.3), (0, 0, 0), "z", 9.7, 10.3)}
    face = ring(None, (P.L_COXA, 0, 0), "y", 45, 60, at=K.Y_COXA[1])
    return s, ALU, 5.0, fixed, {n: [(face, F, (0, 0, 0), FOOT)] for n, F in CASES.items()}


def femur():
    s = K.femur("drive").union(K.femur("idle")).union(K.femur_spacer()).union(K.femur_spacer().translate((0, 0, -2 * K.SPACERS[0][1])))
    a = np.radians(P.FEMUR_UP)
    R = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    foot = R @ (FOOT - [P.L_COXA, 0, 0])
    b = K.BEARING_BIG[1] / 2
    fixed = {"output bolts": ring(None, (0, 0, 0), "y", 9, 30, at=K.Y_DRIVE[0]),
             "hip bearing": ring((K.Y_IDLE[0] - K.CUP, K.Y_IDLE[1] - 1.6), (0, 0, 0), "y", b - .3, b + .3)}
    k = (P.L_FEMUR, 0, 0)
    d, i = ring(None, k, "y", 33, 44, at=K.Y_DRIVE[0]), ring((K.Y_IDLE[0] - K.CUP, K.Y_IDLE[1] - 1.6), k, "y", b - .3, b + .3)
    both = lambda x: d(x) | i(x)
    return s, ALU, 4.5, fixed, {n: [(both, R @ np.array(F, float), (0, 0, 0), foot)] for n, F in CASES.items()}


def knuckle():
    knee, _ = to_knee(FOOT)
    L = to_knee(FOOT - knee)[1]
    fixed = {"output bolts": ring(None, (0, 0, 0), "y", 8, 27, at=K.Y_KNUCKLE[1]),
             "knee bearing": ring((K.Y_IDLE[0], K.Y_IDLE[1] - .1), (0, 0, 0), "y", 12.2, 12.8)}
    bore = ring((K.CLAMP_R[0] + 7, K.CLAMP_R[1]), (0, K.Y_TUBE, 0), "x", 14.5, 15.5)
    cases = {}
    for n, F in CASES.items():
        F = np.array(F, float) + ([0.4 * F[2], 0, 0])       # the tibia also works 25 deg off vertical: part of the load bends it
        cases[n] = [(bore, to_knee(F)[1], (0, 0, 0), L)]
    return K.knuckle(), ALU, 4.0, fixed, cases


def _deck(level, half, root):
    s = K.deck(level, half)
    x, y = root
    span = P.GAP + (5.5 if level == "bottom" else 0)
    r, z = (16, (P.DECK - 8.4, P.DECK - 1.6)) if level == "bottom" else (26, (P.DECK - 8.4, P.DECK - 1.6))
    clamp = lambda q: (np.abs(q[1] - K.RAIL_Y) < 10) & (np.abs(q[2] - (0 if level == "top" else P.DECK)) < .1)
    posts = [c for c in K.POSTS]
    post = lambda q: np.any([np.hypot(q[0] - a, q[1] - b) < 8 for a, b in posts], axis=0) & (np.abs(q[2]) < .1)
    cases = {}
    for n, F in CASES.items():
        M = F[2] * P.STAND_R - F[0] * P.STAND_H         # tips the coxa outwards; a couple between the two bearings
        H = np.hypot(M / span + F[0] / 2, F[1])
        sign = -1 if level == "bottom" else 1
        cases[n] = [(ring(z, (x, y, 0), "z", r - .3, r + .3), (0, sign * H, F[2] / 2), (0, 0, 0), (x, y, 0))]
    return s, ALU, 5.0, {"rail": clamp, "posts": post}, cases


def deck_top():
    return _deck("top", "rear", P.LEGS["R"][:2])


def deck_bottom():
    return _deck("bottom", "rear", P.LEGS["R"][:2])


def claw_block():
    ball = np.array([P.L_FORE, K.Y_TUBE, 0])
    fixed = {"tube": ring((K.CLAW_X - 34, K.CLAW_X - 1), (0, K.Y_TUBE, 0), "x", 14.5, 15.5)}
    pins = lambda x: np.any([np.hypot(x[0] - K.PIVOT[0], x[1] - K.Y_TUBE - s * K.PIVOT[1]) < 4.4 for s in (1, -1)], axis=0)
    return K.claw_block(), ALU, 3.5, fixed, {"work": [(pins, (60, 60, 125), (0, 0, 0), ball)], "fall": [(pins, (150, 150, 350), (0, 0, 0), ball)]}


def claw_jaw():
    s = K.claw_jaw(True)
    c = np.array([P.L_FORE, K.Y_TUBE, 0])
    pin = lambda x: np.hypot(x[0] - K.PIVOT[0], x[1] - K.Y_TUBE - K.PIVOT[1]) < 4.4
    toggle = lambda x: x[0] < K.CLAW_X + 12.3                # stops against the block, where the toggle pushes
    cup = lambda x: np.abs(np.linalg.norm(x - c[:, None], axis=0) - K.BALL_R - .4) < .5
    return s, PETG, 3.5, {"pin": pin, "toggle": toggle}, {"work": [(cup, (40, 80, 90), (0, 0, 0), c)], "fall": [(cup, (100, 200, 250), (0, 0, 0), c)]}


ALL = dict(coxa=coxa, femur=femur, knuckle=knuckle, deck_top=deck_top, deck_bottom=deck_bottom, claw_block=claw_block, claw_jaw=claw_jaw)


def run(name):
    import fea
    shape, mat, h, fixed, cases = ALL[name]()
    mesh = fea.mesh_shape(shape.val(), h=h, hmin=h / 4)
    res = fea.Model(mesh, mat).solve(fixed, list(cases.values()), exclude_r=2.0)
    out = {"mass_kg": round(shape.val().Volume() * (2.7e-6 if mat is ALU else 1.02e-6), 3), "elements": int(mesh.t.shape[1])}
    (HERE / "stress").mkdir(exist_ok=True)
    for c, r in zip(cases, res):
        disp = np.linalg.norm(np.stack([r.u[r.basis.split_indices()[k]] for k in range(3)]), axis=0).max()
        out[c] = dict(peak_mpa=round(r.peak(), 1), max_mpa=round(r.hot()[0][0], 1), at=[round(float(v)) for v in r.hot()[0][1]],
                      next_mpa=[round(float(v), 1) for v, _ in r.hot(k=4, min_sep=20)[1:]],
                      deflection_mm=round(float(disp), 2))
    last = res[-1]
    np.savez_compressed(HERE / "stress" / f"{name}.npz", p=mesh.p.astype(np.float32), t=mesh.t.astype(np.int32), vm=last.vm.astype(np.float32))
    print("RESULT", json.dumps({name: out}), flush=True)


def main():
    if len(sys.argv) > 1:
        return run(sys.argv[1])
    todo, live, table = list(ALL), [], {}
    while todo or live:
        while todo and len(live) < 3:
            n = todo.pop(0)
            live.append((n, subprocess.Popen([sys.executable, __file__, n], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)))
        n, pr = live.pop(0)
        o, e = pr.communicate()
        hit = [l for l in o.splitlines() if l.startswith("RESULT")]
        if hit:
            table.update(json.loads(hit[0][7:]))
            print(n, table[n])
        else:
            print(n, "FAILED", e[-600:])
    (HERE / "stress.json").write_text(json.dumps(table, indent=1))


if __name__ == "__main__":
    main()
