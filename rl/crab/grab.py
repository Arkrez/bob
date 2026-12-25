"""Pick things up: the crab stands (or walks) on the footstep plan and its claws grab stones off the ground.

    python grab.py                        # success rate by weight, size and aiming error
    python grab.py --video grab.mp4       # one pick, carry and drop, filmed

The reach is worked out by inverse kinematics from where the thing is, as the camera would have to tell it. Nothing is learned.
"""
import argparse
import json
import os
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco   # noqa: E402

import kin   # noqa: E402
import model as M   # noqa: E402

GRIP = .070                               # elbow to the part of the pads that holds, near the tips
SPEED = np.radians([150, 120, 150, 200])       # how fast the arm's targets move, rad/s
DT = .02
MID, OPEN = .011, np.radians(58)
SWEET, SHIFT, CROUCH = (.102, 0.), .020, .012 # where a thing should lie from the shoulder; how far the body may shift to put it there; how far it squats
SPREAD = (.018, .018)                      # how far off that spot, forward and sideways, things lie in the tests; the crab steps closer first if it is further


BEND = np.radians(np.arange(-105, 40.1, .5))


def arm_ik(p, side=0.):
    """Point (3,) from the shoulder's turning axis, y outward -> turn, raise, elbow, so that it lies `side` metres from the fixed finger. The claw folds inward, like a crab's."""
    X = M.UPPER + GRIP * np.cos(BEND) - side * np.sin(BEND)                 # along and across the raised arm
    Y = GRIP * np.sin(BEND) + side * np.cos(BEND)
    z = p[2] - M.LIFT_H
    h = np.hypot(X, M.RISE)
    up = np.arcsin(np.clip(z / h, -1, 1)) - np.arctan2(M.RISE, X)
    out = X * np.cos(up) - M.RISE * np.sin(up)
    turn = np.arctan2(p[1], p[0]) - np.arctan2(Y, out)
    miss = np.abs(np.hypot(out, Y) - np.hypot(p[0], p[1])) + (abs(z) > h) + np.where((up < M.ARM_LO[1]) | (up > M.ARM_HI[1]) | (turn < M.ARM_LO[0]) | (turn > M.ARM_HI[0]), 1, 0)
    k = np.flatnonzero(miss < .0012)
    if not len(k):
        return None
    k = k[np.argmin(np.abs(BEND[k] - np.radians(-10)) + 100 * miss[k])]     # the straighter of two choices keeps the claw level
    return np.array([turn[k], up[k], BEND[k]])


class Crab:
    def __init__(self, thing="", scene="", visual=False, seed=0):
        self.m = mujoco.MjModel.from_xml_string(M.build(visual=visual, terrain=False, live=True, scene=scene + thing))
        self.m.opt.timestep = .002
        self.m.opt.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
        self.m.opt.impratio = 10
        self.m.opt.iterations = 30
        self.m.opt.noslip_iterations = 4                      # stops the solver letting a held thing creep
        self.d = mujoco.MjData(self.m)
        self.arm = {n: M.CARRY.copy() for n in M.ARMS}
        self.goal = {n: M.CARRY.copy() for n in M.ARMS}
        self.phase, self.cmd, self.want, self.lean, self.height = np.zeros(1), np.zeros((1, 3)), np.zeros(3), 0., 0.
        self.shift, self.want_shift = np.zeros(3), np.zeros(3)                  # the body moved over still feet: forward, left, down
        self.peak = np.zeros(4)
        d = self.d
        root = self.m.joint("yaw_LF").qposadr[0]
        self.q0 = root - 7
        d.qpos[self.q0:self.q0 + 3] = [0, 0, kin.STAND + .001]
        q = kin.ik(kin.HOME[None])[0]
        for i, n in enumerate(M.LEGS):
            for j, k in enumerate(("yaw", "lift", "knee")):
                d.joint(f"{k}_{n}").qpos = q[i, j]
        for n in M.ARMS:
            for j, k in enumerate(M.ARM_JOINTS):
                d.joint(f"{k}_{n}").qpos = M.CARRY[j]
        self.act = {(k, n): self.m.actuator(f"{k}_{n}").id for n in M.LEGS for k in ("yaw", "lift", "knee")} | {(k, n): self.m.actuator(f"{k}_{n}").id for n in M.ARMS for k in M.ARM_JOINTS}
        mujoco.mj_forward(self.m, d)
        self.frames = None

    def step(self):
        """One 50 Hz control step."""
        d = self.d
        self.cmd += np.clip(self.want - self.cmd, -DT * np.array([.2, .2, 1.5]), DT * np.array([.2, .2, 1.5]))
        moving = np.abs(self.cmd).sum() > 1e-3
        if moving:
            self.phase = (self.phase + DT / kin.PERIOD) % 1
        f = kin.feet(self.phase, self.cmd)[0][0] if moving else kin.HOME.copy()
        # crouch and bow by moving the feet the other way
        c, s = np.cos(self.lean), np.sin(self.lean)
        f = f.copy()
        self.shift += np.clip(self.want_shift - self.shift, -.05 * DT, .05 * DT)
        f[:, :2] -= self.shift[:2]
        f[:, 2] += self.height + self.shift[2]
        f = np.stack([c * f[:, 0] - s * f[:, 2], f[:, 1], s * f[:, 0] + c * f[:, 2]], 1)
        q = kin.ik(f[None])[0]
        for i, n in enumerate(M.LEGS):
            for j, k in enumerate(("yaw", "lift", "knee")):
                d.ctrl[self.act[k, n]] = q[i, j]
        for n in M.ARMS:
            self.arm[n] += np.clip(self.goal[n] - self.arm[n], -SPEED * DT, SPEED * DT)
            for j, k in enumerate(M.ARM_JOINTS):
                d.ctrl[self.act[k, n]] = self.arm[n][j]
        for _ in range(round(DT / self.m.opt.timestep)):
            mujoco.mj_step(self.m, d)
        for j, k in enumerate(M.ARM_JOINTS):
            self.peak[j] = max(self.peak[j], *(abs(d.actuator_force[self.act[k, n]]) for n in M.ARMS))
        if self.frames:
            self.frames()

    def run(self, t):
        for _ in range(round(t / DT)):
            self.step()

    def reach(self, n, p, side=0., above=0.):
        """Send a claw to a point in the world, with the point `side` metres from its fixed finger and the arm raised by `above` radians."""
        b = self.d.body("base")
        q = b.xmat.reshape(3, 3).T @ (np.asarray(p) - b.xpos) - [M.SHOULDER[0], M.ARMS[n] * M.SHOULDER[1], M.SHOULDER[2]]
        a = arm_ik([q[0], M.ARMS[n] * q[1], q[2]], side)
        if a is None:
            return False
        self.goal[n][:3] = a + [0, above, 0]
        return True


def stone(shape, size, mass, pos, mu, name="thing", color=".62 .6 .56 1"):
    s = {"ball": f"{size / 2}", "box": f"{size / 2} {size / 2} {size / 2}", "stone": f"{size * .7} {size / 2} {size * .42}", "stick": f"{size / 2} .03"}[shape]
    t = {"ball": "sphere", "box": "box", "stone": "ellipsoid", "stick": "cylinder"}[shape]
    z = {"ball": size / 2, "box": size / 2, "stone": size * .42, "stick": size / 2}[shape]
    e = ' euler="0 1.5708 0"' if shape == "stick" else ""
    return (f'<body name="{name}" pos="{pos[0]} {pos[1]} {z + .0005}"{e}><freejoint/><geom name="{name}" type="{t}" size="{s}" mass="{mass}" '
            f'friction="{mu} .01 .001" priority="1" solref=".008 1" condim="4" contype="15" conaffinity="15" rgba="{color}"/></body>')


def line_up(c, n, target):
    """Shift the body over its feet, so that the thing lies where this claw meets the ground level."""
    b = c.d.body("base")
    p = (b.xmat.reshape(3, 3).T @ (np.array([*target, 0]) - b.xpos))[:2] + c.shift[:2]
    c.want_shift[:2] = np.clip(p - [M.SHOULDER[0] + SWEET[0], M.ARMS[n] * (M.SHOULDER[1] + SWEET[1])], -SHIFT, SHIFT)
    c.want_shift[2] = CROUCH
    c.run(max(np.abs(c.want_shift - c.shift)) / .05 + .2)


def pick(c, n, target, size, z=.010):
    """Line up, open wide, hover, come straight down with the thing midway between the fingers, shut, lift. Returns False if out of reach."""
    side = max(size / 2 + .003, MID)
    line_up(c, n, target)
    hover = next((h for h in (.045, .035, .025, .018) if c.reach(n, [*target, z + h], side)), None)
    if hover is None or not c.reach(n, [*target, z], side):
        c.want_shift[:] = 0
        c.run(.8)
        return False
    c.reach(n, [*target, z + hover], side)
    c.goal[n][3] = OPEN
    c.run(1.0)
    for h in np.linspace(hover, 0, 12):
        c.reach(n, [*target, z + h], side)
        c.run(.08)
    c.run(.2)
    c.goal[n][3] = -.25                        # shut; the servo's torque limit sets the squeeze
    c.run(.6)
    c.goal[n][1] += np.radians(35)             # straight up first, then fold in
    c.run(.5)
    c.goal[n][:2] = M.CARRY[:2]                # swing out before folding in, to miss the other claw
    c.want_shift[:] = 0
    c.run(.35)
    c.goal[n][2] = M.CARRY[2]
    c.run(.75)
    return True


def holding(c, n):
    """What the claw servo itself can tell: it stopped before the claw was shut."""
    return c.d.joint(f"grip_{n}").qpos[0] > M.ARM_LO[3] + np.radians(4)


def trial(r, shape, size, mass, aim, n, goes=3):
    """How many goes it took to pick a thing up, 0 if it never did, None if it lay out of reach. Before each go the camera looks again, with a fresh error."""
    x, y = M.SHOULDER[0] + SWEET[0] + r.uniform(-1, 1) * SPREAD[0], M.ARMS[n] * (M.SHOULDER[1] + SWEET[1]) + r.uniform(-1, 1) * SPREAD[1]
    c = Crab(stone(shape, size, mass, (x, y), r.uniform(.5, .9)))
    for go in range(1, goes + 1):
        at = c.d.body("thing").xpos[:2] + r.normal(0, aim, 2)
        if not pick(c, n, at, size):
            return None if go == 1 else 0      # it rolled away: the crab would have to walk after it
        c.run(1.0)
        if holding(c, n):
            break
    return go if np.linalg.norm(c.d.body("thing").xpos - c.d.site(f"grip_{n}").xpos) < .03 else 0


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--video")
    p.add_argument("--tries", type=int, default=24)
    a = p.parse_args()
    from concurrent.futures import ProcessPoolExecutor
    if a.video:
        import film
        film.grab(a.video)
        sys.exit()
    out = {}
    with ProcessPoolExecutor(4) as ex:
        cases = [(s, z, m, .002) for s in ("stone", "ball", "stick") for z in (.012, .020) for m in (.02, .05)] + [("stone", .02, m, .002) for m in (.08, .12, .16)] + [("stone", .02, .03, e) for e in (0, .004, .006)]
        jobs = {}
        for i, cs in enumerate(cases):
            jobs[cs] = [ex.submit(trial, np.random.default_rng(100 * i + k), *cs, "rl"[k % 2]) for k in range(a.tries)]
        for cs, fs in jobs.items():
            r = [f.result() for f in fs]
            ok, first, miss = sum(bool(x) for x in r), sum(x == 1 for x in r), sum(x is None for x in r)
            key = f"{cs[0]} {cs[1] * 1000:.0f} mm, {cs[2] * 1000:.0f} g, aim off by {cs[3] * 1000:.0f} mm"
            out[key] = dict(picked=ok, first_go=first, tries=len(r), out_of_reach=miss)
            print(f"{key:45s} {ok}/{len(r)}  first go {first}  out of reach {miss}", flush=True)
    (HERE / "policies" / "grab.json").write_text(json.dumps(out, indent=1))
