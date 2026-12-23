"""Bob V3 on a lawn: walk to a velocity command while the arms hold and work an EGO tool. A batched SB3 VecEnv.

A classical layer plans the feet (kin.feet) and the arms (kin.arms: keeps the tool where it was asked while the body
moves). The policy adds a correction to all 24 joint targets at 50 Hz. Zero action = the classical controller alone,
which is the baseline eval.py compares against.

Slopes are made by tilting gravity, bumps by a height field.
"""
import os
import time
from concurrent.futures import ThreadPoolExecutor

import gymnasium as gym
import mujoco
import numpy as np
from stable_baselines3.common.vec_env import VecEnv

import kin
import model as M
import poses
from model import P, TOOLS

DT, SUB = 0.02, 5
EPISODE = 12.0
ACT = np.array([0.20, 0.25, 0.25] * 6 + [0.10, 0.12, 0.12] * 2)
PEAK, RATED = M.PEAK, M.RATED
POSES = dict(np.load(M.HERE / "poses.npz"))
VMAX = {"none": (-.35, .50, .35, .6), "mower": (0.0, .35, 0.0, .2)}          # vx min, vx max, |vy|, |wz|
VTOOL = (-.25, .30, .25, .4)
LEAN = {"none": 0.02, "mower": 0.0}                                          # feet shifted forward under a front load (m)
MOW = np.array([M.MOWER_GRIP[0] + [0, 0, 0]])
OBS = 3 + 3 + 3 + 3 + 2 + 24 + 24 + 24 + 6 + 6 + 3 + 3 + 6
W = dict(lin=2.0, yaw=0.8, head=1.6, alive=0.4, level=-3.0, height=-12.0, lin_z=-0.8, ang=-0.06, over=-0.25, torque=-0.05,
         rate=-0.012, act=-0.006, slip=-0.5, sched=0.4, jerk_head=-0.02)
FALL = -4.0


def quat_R(q):
    w, x, y, z = q.T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
                     np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
                     np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)], 1)


class CrabEnv(VecEnv):
    def __init__(self, n=96, tools=TOOLS, threads=None, seed=0, level=1.0, randomize=True, pushes=True, fixed=None, visual=False,
                 forces=True):
        super().__init__(n, gym.spaces.Box(-np.inf, np.inf, (OBS,), np.float32), gym.spaces.Box(-1, 1, (24,), np.float32))
        self.rng = np.random.default_rng(seed)
        self.level, self.randomize, self.pushes, self.fixed, self.forces = level, randomize, pushes, fixed, forces
        self.tool = np.array([TOOLS.index(tools[i % len(tools)]) for i in range(n)])
        self.name = [TOOLS[t] for t in self.tool]
        self.pool = ThreadPoolExecutor(threads or os.cpu_count())
        self.chunks = [range(k, n, 16) for k in range(min(16, n))]
        xml = {t: M.build(t, visual=visual, terrain=True) for t in set(self.name)}
        self.m = [mujoco.MjModel.from_xml_string(xml[t]) for t in self.name] if n <= 12 else self._clone(xml)
        self.d = [mujoco.MjData(m) for m in self.m]
        m0 = self.m[0]
        self.feet_g = np.array([mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_GEOM, "foot_" + l) for l in M.LIMBS[:6]])
        self.ids = []
        for m, t in zip(self.m, self.name):
            g = lambda kind, s: mujoco.mj_name2id(m, kind, s)
            self.ids.append(dict(head=g(mujoco.mjtObj.mjOBJ_SITE, "head"), body=g(mujoco.mjtObj.mjOBJ_BODY, "mower" if t == "mower" else "tool"),
                                 pin=(m.joint("ball_pin").qposadr[0] if t not in ("none", "mower") else -1), hull=g(mujoco.mjtObj.mjOBJ_GEOM, "hull"),
                                 mow=(m.joint("mower").qposadr[0], m.joint("mower").dofadr[0]) if t == "mower" else None,
                                 fg=np.array([g(mujoco.mjtObj.mjOBJ_GEOM, "foot_" + l) for l in M.LIMBS[:6]]), mass0=m.body_mass.copy()))
        # joint addresses: the tool's two passive hinges sit between the left and right arm
        self.qa = np.stack([[m.jnt_qposadr[m.actuator_trnid[a, 0]] for a in range(24)] for m in self.m])
        self.va = np.stack([[m.jnt_dofadr[m.actuator_trnid[a, 0]] for a in range(24)] for m in self.m])
        self.held = np.array([t not in ("none", "mower") for t in self.name])
        self.mower = np.array([t == "mower" for t in self.name])
        gait = ["tripod" if t == "none" else "tetrapod" for t in self.name]
        self.offset = np.stack([kin.GAITS[g][0] for g in gait])
        self.duty = np.array([kin.GAITS[g][1] for g in gait])
        self.period = np.array([kin.PERIOD[g] for g in gait])
        self.lean = np.array([LEAN.get(t, 0.08) for t in self.name])
        self.vmax = np.array([VMAX.get(t, VTOOL) for t in self.name])
        self.spacing = np.array([poses.spacing(t) if h else .4 for t, h in zip(self.name, self.held)])
        self.elbows = np.array([POSES[t + "_elbows"] if h else (0, 0) for t, h in zip(self.name, self.held)], bool)
        self.hoff = np.array([poses.head_offset(t) if h else 0. for t, h in zip(self.name, self.held)])
        self.hs = np.array([poses.hips(t) for t in self.name])                       # standing height of the hips
        self.force = np.array([P.TOOLS[t]["force"] if t != "none" else 0. for t in self.name])
        z = lambda *s: np.zeros((n,) + s)
        self.t, self.phase, self.next_cmd, self.next_pose, self.next_push = z(), z(), z(), z(), z()
        self.cmd, self.cmd_goal, self.pose, self.pose_goal = z(3), z(3), z(5), z(5)
        self.last, self.ext, self.fscale, self.slope = z(24), z(3), z(), z(2)
        self.fields = z(101, 101)
        self.foot_xy, self.ep_ret, self.ep_len = z(6, 2), z(), np.zeros(n, int)
        self.vf, self.last_head = z(3), z(3)
        self.stats = {}
        self.ref = z(24)
        self.grav = np.tile([0, 0, -1.0], (n, 1))
        self.metric_sum = {}

    def _clone(self, xml):
        import copy
        base = {t: mujoco.MjModel.from_xml_string(x) for t, x in xml.items()}
        return [copy.copy(base[t]) for t in self.name]

    # ------------------------------------------------------------ terrain
    def ground(self, i, x, y):
        """Terrain height at world points (i, x, y broadcast)."""
        f = self.fields
        cx, cy = np.clip((x + 8) / 16 * 100, 0, 99.999), np.clip((y + 8) / 16 * 100, 0, 99.999)
        c, r = cx.astype(int), cy.astype(int)
        u, v = cx - c, cy - r
        return f[i, r, c] * (1 - u) * (1 - v) + f[i, r, c + 1] * u * (1 - v) + f[i, r + 1, c] * (1 - u) * v + f[i, r + 1, c + 1] * u * v

    def _terrain(self, i):
        r, lv = self.rng, self.level * self.rng.random()
        g = np.linspace(-8, 8, 101)
        X, Y = np.meshgrid(g, g)
        h = np.zeros_like(X)
        for _ in range(7):
            k = 2 * np.pi / r.uniform(0.7, 3.0)
            a = r.uniform(0, 2 * np.pi)
            h += r.uniform(.3, 1) * np.sin(k * (np.cos(a) * X + np.sin(a) * Y) + r.uniform(0, 6.3))
        h = h / 4 * 0.03 * lv + r.uniform(-1, 1, h.shape) * 0.012 * lv       # +-30 mm swells, +-12 mm tufts
        self.fields[i] = h - h.min()
        self.m[i].hfield_data[:] = self.fields[i].ravel().astype(np.float32)
        tilt, a = np.radians(12) * lv * r.random(), r.uniform(0, 2 * np.pi)
        g = -np.array([np.sin(tilt) * np.cos(a), np.sin(tilt) * np.sin(a), np.cos(tilt)])
        self.grav[i] = g
        self.m[i].opt.gravity[:] = 9.81 * g

    # ------------------------------------------------------------ commands
    def _new_cmd(self, i):
        if self.fixed is not None:
            c = np.array(self.fixed(i, self.t[i]) if callable(self.fixed) else self.fixed, float)
        else:
            lo, hi, vy, wz = self.vmax[i]
            r = self.rng
            c = np.array([r.uniform(lo, hi), r.uniform(-vy, vy), r.uniform(-wz, wz)])
            u = r.random()
            if u < .15:
                c[:] = 0
            elif u < .35:
                c[1:] = 0
            elif u < .5:
                c[[0, 2]] = 0
            elif u < .6:
                c[:2] = 0
        self.cmd_goal[i] = c
        self.next_cmd[i] = self.t[i] + self.rng.uniform(3, 5)

    def _new_pose(self, i, first=False):
        p = POSES[self.name[i]]
        k = p[self.rng.integers(len(p), size=1 if first else 12)]
        if first:
            self.pose_goal[i] = k[0]
        else:
            ok = np.flatnonzero(poses.path_ok(self.name[i], self.pose[i], k, self.elbows[i]))
            if len(ok):
                self.pose_goal[i] = k[ok[0]]
        if first:
            self.pose[i] = self.pose_goal[i]
        self.next_pose[i] = self.t[i] + self.rng.uniform(3, 6)

    # ------------------------------------------------------------ reference
    def _state(self):
        n = self.num_envs
        self.qpos = np.stack([d.qpos[:7] for d in self.d])
        self.qvel = np.stack([d.qvel[:6] for d in self.d])
        self.q = np.stack([d.qpos[a] for d, a in zip(self.d, self.qa)])
        self.v = np.stack([d.qvel[a] for d, a in zip(self.d, self.va)])
        self.R = quat_R(self.qpos[:, 3:7])
        yaw = np.arctan2(self.R[:, 1, 0], self.R[:, 0, 0])
        c, s, o, l = np.cos(yaw), np.sin(yaw), np.zeros(n), np.ones(n)
        self.H = np.stack([np.stack([c, -s, o], -1), np.stack([s, c, o], -1), np.stack([o, o, l], -1)], 1)     # heading frame
        i = np.arange(n)[:, None]
        off = np.array([[.25, .25], [.25, -.25], [-.25, .25], [-.25, -.25], [0, 0]])
        px = self.qpos[:, :1] + off[:, 0]
        py = self.qpos[:, 1:2] + off[:, 1]
        self.floor = self.ground(i, px, py).mean(1)
        self.h = self.qpos[:, 2] - self.floor
        self.head = np.stack([d.site_xpos[k["head"]] if k["head"] >= 0 else d.qpos[:3] for d, k in zip(self.d, self.ids)])

    def _reference(self):
        """Joint targets of the classical layer, and where the tool's working end should be (world)."""
        n = self.num_envs
        f, self.swing = kin.feet(self.phase, self.cmd, self.offset, self.duty, self.period, self.lean, self.hs - M.STAND_H)
        ql, _ = kin.ik(f, np.arange(6)[None], M.LT)
        rear, d = kin.shaft(self.pose)
        origin = np.concatenate([self.qpos[:, :2], (self.floor + self.hs)[:, None]], 1)
        rw = origin + np.einsum("nij,nj->ni", self.H, rear)
        dw = np.einsum("nij,nj->ni", self.H, d)
        self.head_ref = rw + dw * self.hoff[:, None]
        rb = np.einsum("nji,nj->ni", self.R, rw - self.qpos[:, :3])                       # into the (tilted) body frame
        db = np.einsum("nji,nj->ni", self.R, dw)
        qa, _ = kin.arms(rb, db, self.spacing, self.elbows)
        ref = np.concatenate([ql.reshape(n, 18), qa], 1)
        ref[~self.held, 18:] = self.arm_rest[~self.held]
        return ref

    @property
    def arm_rest(self):
        if not hasattr(self, "_rest"):
            tuck = np.array([-.25, 1.1, 1.0, .25, 1.1, 1.0])                              # claws folded up in front, crab-style
            g = np.array([[M.MOWER_GRIP[k][0] * -1, M.MOWER_GRIP[k][1], M.MOWER_GRIP[k][2] + M.WHEEL_R - M.STAND_H] for k in (0, 1)])
            q = [min((kin.ik(g[k], 6 + k, M.LA, up) for up in (True, False)), key=lambda a: (a[1] > 1e-6, np.abs(a[0]).sum()))[0] for k in (0, 1)]
            self._rest = np.where(self.mower[:, None], np.concatenate(q), tuck)
        return self._rest

    def _reset_one(self, i):
        m, d, k, r = self.m[i], self.d[i], self.ids[i], self.rng
        self._terrain(i)
        if self.randomize:
            m.body_mass[:] = k["mass0"] * r.uniform(.95, 1.08)
            if k["body"] >= 0:
                m.body_mass[k["body"]] = k["mass0"][k["body"]] * r.uniform(.8, 1.2)
            s = r.uniform(.85, 1.15, 24)
            kp, kv = M.KP * s, M.KV * s
            m.actuator_gainprm[:, 0], m.actuator_biasprm[:, 1], m.actuator_biasprm[:, 2] = kp, -kp, -kv
            m.geom_friction[k["fg"], 0] = m.geom_friction[0, 0] = r.uniform(.55, 1.0)
        mujoco.mj_resetData(m, d)
        self.t[i], self.phase[i], self.last[i] = 0, r.random(), 0
        self.next_push[i] = r.uniform(2, 6)
        self._new_cmd(i)
        self.cmd[i] = 0
        if self.held[i]:
            self._new_pose(i, first=True)
        self.fscale[i] = r.uniform(.3, 1.2) if self.forces else 0
        a = r.uniform(0, 2 * np.pi)
        # direction of the working load: string and hedge drag come from anywhere level; the saw is pushed up and along its
        # pole by the branch, with little sideways load (its ext is: along the pole, sideways, up)
        self.ext[i] = [r.uniform(-.5, .5), r.uniform(-.15, .15), 1.0] if self.name[i] == "polesaw" else [np.cos(a), np.sin(a), r.uniform(-.2, .4)]
        yaw = r.uniform(-np.pi, np.pi) if self.fixed is None else 0.0
        d.qpos[3:7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
        c, s = np.cos(yaw), np.sin(yaw)
        f = kin.HOME + [self.lean[i], 0, 0]
        fx, fy = c * f[:, 0] - s * f[:, 1], s * f[:, 0] + c * f[:, 1]
        d.qpos[2] = self.hs[i] + self.ground(i, fx, fy).max() + .004
        if k["mow"]:
            a0 = k["mow"][0]
            x = M.MOWER_GRIP[0, 0] * -2
            d.qpos[a0:a0 + 7] = [c * x, s * x, M.WHEEL_R + self.ground(i, c * x, s * x) + .02, *d.qpos[3:7]]
        return i

    def _pose_joints(self, idx):
        """Put the joints of freshly reset robots on the reference pose."""
        self._state()
        ref = self._reference()
        for i in idx:
            d = self.d[i]
            d.qpos[self.qa[i]] = ref[i]
            if self.held[i]:
                q = ref[i, 18:21]
                a, e = M.AZ[6] + q[0], q[1] + q[2]
                Rf = np.array([[np.cos(a) * np.cos(e), -np.sin(a), -np.cos(a) * np.sin(e)], [np.sin(a) * np.cos(e), np.cos(a), -np.sin(a) * np.sin(e)],
                               [np.sin(e), 0, np.cos(e)]])
                R0 = np.array([[0, 0, -1], [0, 1, 0], [1, 0, 0.]])
                _, dd = kin.shaft(self.pose[i])
                v = (Rf @ R0).T @ dd
                d.qpos[self.ids[i]["pin"]:self.ids[i]["pin"] + 2] = [np.arctan2(-v[2], v[0]), np.arcsin(np.clip(v[1], -1, 1))]
            d.ctrl[:] = ref[i]
            mujoco.mj_forward(self.m[i], d)
            self.foot_xy[i] = d.geom_xpos[self.ids[i]["fg"], :2]

    # ------------------------------------------------------------ VecEnv
    def reset(self):
        if self._seeds and self._seeds[0] is not None:
            self.rng = np.random.default_rng(self._seeds[0])
        self._reset_seeds()
        for i in range(self.num_envs):
            self._reset_one(i)
        self._pose_joints(range(self.num_envs))
        self.ep_ret[:], self.ep_len[:] = 0, 0
        self._state()
        self.ref = self._reference()
        self.touch = np.ones((self.num_envs, 6), bool)
        self.last_head = self.head.copy()
        return self._obs()

    def step_async(self, a):
        self.a = np.clip(np.asarray(a, float), -1, 1)

    def _physics(self, idx):
        for i in idx:
            d = self.d[i]
            mujoco.mj_step(self.m[i], d, SUB)
            mujoco.mj_kinematics(self.m[i], d)

    def step_wait(self):
        n, a = self.num_envs, self.a
        target = np.clip(self.ref + ACT * a, np.tile(M.JLO, 8) - 9 * (np.arange(24) >= 18), np.tile(M.JHI, 8) + 9 * (np.arange(24) >= 18))
        push = np.flatnonzero(self.t > self.next_push) if self.pushes else []
        for i in push:
            self.d[i].qvel[:2] += self.rng.uniform(-.35, .35, 2)
            self.next_push[i] = self.t[i] + self.rng.uniform(3, 7)
        for i in range(n):
            d, k = self.d[i], self.ids[i]
            d.ctrl[:] = target[i]
            if self.held[i]:
                F = self._tool_force(i)
                d.xfrc_applied[k["body"], :3] = F
                d.xfrc_applied[k["body"], 3:] = np.cross(d.site_xpos[k["head"]] - d.xipos[k["body"]], F)
            elif k["mow"]:
                x = d.xmat[k["body"]][[0, 3, 6]]
                v = d.qvel[k["mow"][1]:k["mow"][1] + 3] @ x
                d.xfrc_applied[k["body"], :3] = -x * self.force[i] * self.fscale[i] * np.tanh(v / .05)      # cut grass drags on the deck
        list(self.pool.map(self._physics, self.chunks))
        self.t += DT
        self.phase = (self.phase + DT / self.period) % 1.0
        self.cmd += np.clip(self.cmd_goal - self.cmd, -DT * np.array([.5, .5, 1.0]), DT * np.array([.5, .5, 1.0]))
        self.pose += np.clip(self.pose_goal - self.pose, -DT * np.array([.12, .12, .12, .3, .3]), DT * np.array([.12, .12, .12, .3, .3]))
        for i in np.flatnonzero(self.t > self.next_cmd):
            self._new_cmd(i)
        for i in np.flatnonzero((self.t > self.next_pose) & self.held):
            self._new_pose(i)
        self._state()
        rew, info = self._reward(a)
        up = self.R[:, 2, 2]
        bad = (self.h < .14) | (up < .75) | ~np.isfinite(self.qpos).all(1)
        rew = np.where(bad, rew + FALL, rew).astype(np.float32)
        out = bad | (self.t >= EPISODE)
        self.last = a.copy()
        self.ep_ret += rew
        self.ep_len += 1
        self.ref = self._reference()
        obs = self._obs()
        infos = [{} for _ in range(n)]
        self.fell, self.done = bad, out
        if out.any():
            idx = np.flatnonzero(out)
            for i in idx:
                infos[i] = {"terminal_observation": obs[i].copy(), "TimeLimit.truncated": bool(not bad[i]),
                            "episode": {"r": float(self.ep_ret[i]), "l": int(self.ep_len[i]), "t": time.time()}, "fell": bool(bad[i]), "tool": self.name[i]}
                self._reset_one(i)
            self._pose_joints(idx)
            self.ep_ret[idx], self.ep_len[idx] = 0, 0
            self._state()
            self.ref = self._reference()
            obs[idx] = self._obs()[idx]
            self.last_head[idx] = self.head[idx]
        return obs, rew, out, infos

    def _tool_force(self, i):
        """Working load on the tool's head: string drag, hedge and saw reaction (comes and goes), or steady blower thrust."""
        F = self.force[i] * self.fscale[i]
        if self.name[i] == "blower":
            k = self.ids[i]
            x = self.d[i].site_xmat[k["head"]][[0, 3, 6]]
            return -F * x
        e = self.ext[i]
        if self.name[i] == "polesaw":
            c, s = np.cos(self.pose[i, 4]), np.sin(self.pose[i, 4])
            e = np.array([c * e[0] - s * e[1], s * e[0] + c * e[1], e[2]])
        on = np.sin(2 * np.pi * self.t[i] / 3.0) > -.3
        return F * on * (self.H[i] @ e) / np.linalg.norm(e)

    def _contacts(self):
        t = np.zeros((self.num_envs, 6), bool)
        for i, d in enumerate(self.d):
            if d.ncon:
                g = d.contact.geom2[:d.ncon]
                t[i] = np.isin(self.ids[i]["fg"], g) | np.isin(self.ids[i]["fg"], d.contact.geom1[:d.ncon])
        return t

    def _reward(self, a):
        v = np.einsum("nji,nj->ni", self.H, self.qvel[:, :3])
        w = self.qvel[:, 3:6]
        k = DT / .25
        self.vf += k * (np.stack([v[:, 0], v[:, 1], w[:, 2]], 1) - self.vf)
        tau = np.stack([d.actuator_force for d in self.d])
        self.tau = tau
        self.touch = self._contacts()
        fxy = np.stack([d.geom_xpos[k_["fg"], :2] for d, k_ in zip(self.d, self.ids)])
        slip = np.linalg.norm(fxy - self.foot_xy, axis=2) / DT * self.touch
        self.foot_xy = fxy
        err = np.linalg.norm(self.head - self.head_ref, axis=1)
        self.head_err = np.where(self.held, err, 0)
        hv = (self.head - self.last_head) / DT
        self.last_head = self.head.copy()
        e2 = ((self.cmd[:, :2] - self.vf[:, :2]) ** 2).sum(1)
        T = dict(lin=np.exp(-e2 / .008), yaw=np.exp(-(self.cmd[:, 2] - self.vf[:, 2]) ** 2 / .03),
                 head=np.where(self.held, .5 * np.exp(-(err / .03) ** 2) + .5 * np.exp(-(err / .12) ** 2), .7), alive=np.ones(len(a)),
                 level=(self.R[:, 2, :2] ** 2).sum(1), height=(self.h - self.hs) ** 2, lin_z=v[:, 2] ** 2, ang=(w[:, :2] ** 2).sum(1),
                 over=(np.maximum(np.abs(tau) / RATED - 1, 0) ** 2).sum(1), torque=((tau / RATED) ** 2).mean(1),
                 rate=((a - self.last) ** 2).sum(1), act=(a ** 2).sum(1), slip=np.minimum(slip, 1).sum(1) / 6,
                 sched=(self.touch != self.swing).mean(1), jerk_head=np.where(self.held, hv[:, 2] ** 2, 0))
        self.terms = T
        return sum(W[k_] * T[k_] for k_ in W) * DT, {}

    def _obs(self):
        n = self.num_envs
        g = np.einsum("nji,nj->ni", self.R, self.grav)
        up = self.R[:, 2, :]                                                # ground normal in the body frame (from the stance feet)
        ph = 2 * np.pi * self.phase
        eh = np.where(self.held[:, None], np.einsum("nji,nj->ni", self.R, self.head_ref - self.head), 0)
        hr = np.where(self.held[:, None], np.einsum("nji,nj->ni", self.R, self.head_ref - self.qpos[:, :3]), 0)
        one = np.eye(6)[self.tool]
        return np.concatenate([g, up, self.qvel[:, 3:6] * .5, self.cmd * 3, np.stack([np.sin(ph), np.cos(ph)], 1), (self.q - self.ref) * 5,
                               self.v * .2, self.last, self.touch.astype(float), self.swing.astype(float), eh * 10, hr, one], 1).astype(np.float32)

    def close(self):
        self.pool.shutdown()

    def get_attr(self, name, indices=None):
        return [getattr(self, name, None)] * self.num_envs

    def set_attr(self, name, value, indices=None):
        setattr(self, name, value)

    def env_method(self, method, *args, indices=None, **kw):
        return [getattr(self, method)(*args, **kw)]

    def env_is_wrapped(self, cls, indices=None):
        return [False] * self.num_envs
