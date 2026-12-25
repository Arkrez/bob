"""The crab in a garden bed, following a walk command. A batched SB3 VecEnv on mujoco.rollout (all cores, no Python per robot).

A footstep plan (kin.py) gives joint targets; the policy adds a correction to all 12, 50 times a second. Zero action = the
plan alone, the baseline in eval.py. The policy only sees what the real robot can measure: tilt and turn rate from the
IMU, and the servos' own positions and speeds.
"""
import copy
import os
import time

import gymnasium as gym
import mujoco
import numpy as np
from mujoco import rollout
from stable_baselines3.common.vec_env import VecEnv

import kin
import model as M

DT, SUB = .02, 5
EPISODE = 14.0
VMAX = np.array([.10, .10, .65])         # forward, sideways m/s, turn rad/s
ACT = np.tile([.18, .30, .30], 4)
SMOOTH = .3
Q, F = 8 + M.NJ, 4 * 4                 # where joint speeds start in the state, and servo torques in the sensors
OBS = 3 + 3 + 3 + 2 + M.NJ * 3
W = dict(lin=2.0, yaw=.8, alive=.3, level=-2.0, height=-400., lin_z=-1.5, ang=-.04, power=-.08, rate=-.06, act=-.004, slip=-1.5, clash=-.5)


def rot(q):
    w, x, y, z = q.T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
                     np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
                     np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)], 1)


def soil(rng, level):
    """A raked bed: rolling ground, clods and a few planted ridges, clods to 12 mm and swells to 30 mm at level 1 (metres)."""
    g = np.linspace(-2.5, 2.5, 101)
    X, Y = np.meshgrid(g, g)
    h = np.zeros_like(X)
    for _ in range(6):
        k, a = 2 * np.pi / rng.uniform(.25, 1.2), rng.uniform(0, 2 * np.pi)
        h += rng.uniform(.3, 1) * np.sin(k * (np.cos(a) * X + np.sin(a) * Y) + rng.uniform(0, 6.3))
    h = h * .0055 + rng.uniform(-1, 1, h.shape) * .0125
    return (h - h.min()) * level


class CrabEnv(VecEnv):
    def __init__(self, n=256, seed=0, level=1.0, randomize=True, pushes=True, command=None, payload=None, threads=None, slope=10., terrains=48):
        super().__init__(n, gym.spaces.Box(-np.inf, np.inf, (OBS,), np.float32), gym.spaces.Box(-1, 1, (M.NJ,), np.float32))
        self.rng = r = np.random.default_rng(seed)
        self.level, self.randomize, self.pushes, self.command, self.payload, self.slope = level, randomize, pushes, command, payload, slope
        base = mujoco.MjModel.from_xml_string(M.build())
        self.base = base
        self.models = [copy.copy(base) for _ in range(n)]
        self.fields = np.stack([soil(r, r.random()) for _ in range(terrains)])
        self.nt = threads or os.cpu_count()
        self.pool = rollout.Rollout(nthread=self.nt)
        self.data = [mujoco.MjData(base) for _ in range(self.nt)]
        spec = mujoco.mjtState.mjSTATE_FULLPHYSICS
        self.state = np.zeros((n, mujoco.mj_stateSize(base, spec)))
        z = lambda *s: np.zeros((n,) + s)
        self.field, self.ground_now = np.zeros(n, int), z(101, 101)
        self.t, self.phase, self.next_cmd, self.next_push = z(), z(), z(), z()
        self.cmd, self.goal, self.last, self.vf, self.grav = z(3), z(3), z(M.NJ), z(3), np.tile([0, 0, -1.], (n, 1))
        self.ep_ret, self.ep_len, self.foot, self.warm = z(), np.zeros(n, int), z(4, 3), z(base.nv)
        self.noise = z(6)
        self.power = z()

    def ground(self, x, y):
        f, i = self.ground_now, np.arange(self.num_envs).reshape((-1,) + (1,) * (np.ndim(x) - 1))
        cx, cy = np.clip((x + 2.5) * 20, 0, 99.999), np.clip((y + 2.5) * 20, 0, 99.999)
        c, r = cx.astype(int), cy.astype(int)
        u, v = cx - c, cy - r
        return f[i, r, c] * (1 - u) * (1 - v) + f[i, r, c + 1] * u * (1 - v) + f[i, r + 1, c] * (1 - u) * v + f[i, r + 1, c + 1] * u * v

    def _new_cmd(self, idx):
        r = self.rng
        for i in idx:
            if self.command is not None:
                c = np.array(self.command(i, self.t[i]) if callable(self.command) else self.command, float)
            else:
                c, u = r.uniform(-1, 1, 3) * VMAX, r.random()
                if u < .10:
                    c[:] = 0
                elif u < .35:
                    c[1:] = 0
                elif u < .6:
                    c[[0, 2]] = 0
                elif u < .7:
                    c[:2] = 0
                else:                                   # keep combined commands inside what the legs can stride
                    c /= max(1, np.abs(c / VMAX).sum())
            self.goal[i] = c
            self.next_cmd[i] = self.t[i] + r.uniform(2.5, 5)

    def _reset(self, idx):
        r, b = self.rng, self.base
        for i in idx:
            m = self.models[i]
            k = r.integers(len(self.fields))
            self.ground_now[i] = self.fields[k] * self.level
            m.hfield_data[:] = (self.ground_now[i] / .1).ravel()
            tilt, a = np.radians(self.slope) * self.level * r.random(), r.uniform(0, 2 * np.pi)
            self.grav[i] = -np.array([np.sin(tilt) * np.cos(a), np.sin(tilt) * np.sin(a), np.cos(tilt)])
            m.opt.gravity[:] = 9.81 * self.grav[i]
            if self.randomize:
                m.body_mass[:] = b.body_mass * r.uniform(.92, 1.12, b.nbody)
                load = r.uniform(0, .16)                                    # something held in the claws
                m.body_ipos[1] = b.body_ipos[1] + r.uniform(-.006, .006, 3) + [.13 * load, 0, 0]
                m.body_mass[1] += load
                m.geom_friction[:, 0] = b.geom_friction[:, 0] * r.uniform(.5, 1.2)
                s = r.uniform(.75, 1.1)                                                                      # battery sag, servo spread
                m.actuator_forcerange[:] = b.actuator_forcerange * s
                m.actuator_gainprm[:, 0] = M.KP * s * r.uniform(.85, 1.15, M.NJ)
                m.actuator_biasprm[:, 1] = -m.actuator_gainprm[:, 0]
                m.dof_frictionloss[6:] = b.dof_frictionloss[6:] * r.uniform(.6, 1.6)
            elif self.payload:
                m.body_mass[1] = b.body_mass[1] + self.payload
                m.body_ipos[1] = b.body_ipos[1] + [.13 * self.payload, 0, 0]
            self.noise[i] = r.normal(0, [.015, .015, .015, .02, .02, .02]) if self.randomize else 0
            yaw = r.uniform(-np.pi, np.pi) if self.command is None else 0
            self.state[i] = 0
            self.state[i, 4:8] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
        idx = np.asarray(idx)
        self.t[idx], self.phase[idx], self.last[idx], self.cmd[idx], self.vf[idx], self.warm[idx] = 0, self.rng.random(len(idx)), 0, 0, 0, 0
        self.next_push[idx] = self.rng.uniform(2, 6, len(idx))
        self._new_cmd(idx)
        self._unpack()
        f = np.einsum("nij,nkj->nki", self.Rm, np.broadcast_to(kin.HOME, (self.num_envs, 4, 3)))
        top = self.ground(f[..., 0], f[..., 1]).max(1)
        self.state[idx, 3] = kin.STAND + top[idx] + .003
        self.state[idx, 8:Q] = kin.ik(kin.HOME[None])[0].ravel()
        self.foot[idx] = np.nan
        self._unpack()

    def _unpack(self):
        s = self.state
        self.pos, self.quat, self.q = s[:, 1:4], s[:, 4:8], s[:, 8:Q]
        self.v, self.w, self.qd = s[:, Q:Q + 3], s[:, Q + 3:Q + 6], s[:, Q + 6:]
        self.Rm = rot(self.quat)
        yaw = np.arctan2(self.Rm[:, 1, 0], self.Rm[:, 0, 0])
        c, s_ = np.cos(yaw), np.sin(yaw)
        self.vb = np.stack([c * self.v[:, 0] + s_ * self.v[:, 1], -s_ * self.v[:, 0] + c * self.v[:, 1], self.v[:, 2]], 1)

    def _plan(self):
        f, self.swing = kin.feet(self.phase, self.cmd)
        self.ref = kin.ik(f).reshape(-1, M.NJ)

    def reset(self):
        self._reset(range(self.num_envs))
        self.ep_ret[:], self.ep_len[:] = 0, 0
        self._plan()
        return self._obs()

    def step_async(self, a):
        self.a = np.clip(np.asarray(a, float), -1, 1)

    def step_wait(self):
        n, a = self.num_envs, self.a
        if self.pushes:
            p = self.t > self.next_push
            self.state[p, Q:Q + 2] += self.rng.uniform(-.18, .18, (p.sum(), 2))
            self.next_push[p] = self.t[p] + self.rng.uniform(3, 7, p.sum())
        a = self.last + SMOOTH * (a - self.last)            # smoothed, so the servos never see the policy's jitter
        self.target = np.clip(self.ref + ACT * a, M.LO.ravel(), M.HI.ravel())
        ctrl = np.repeat(self.target[:, None], SUB, 1)
        st, sens = self.pool.rollout(self.models, self.data, self.state, ctrl, chunk_size=max(1, n // (4 * self.nt)))
        qd_mid = st[:, :, Q + 6:]
        self.state = st[:, -1].copy()
        self._unpack()
        # battery power: a PWM-driven DC motor takes volts x duty x current, and gives nothing back
        duty = sens[:, :, F:F + M.NJ] / M.STALL
        amps = M.I_STALL * (duty - qd_mid / M.FREE)
        self.power = np.maximum(M.VOLTS * duty * amps, 0).sum(2).mean(1)
        self.tau, self.touch = sens[:, -1, F:F + M.NJ], sens[:, -1, F - 4:F] > .02
        self.t += DT
        self.phase = (self.phase + DT / kin.PERIOD) % 1
        self.cmd += np.clip(self.goal - self.cmd, -DT * np.array([.3, .3, 2.]), DT * np.array([.3, .3, 2.]))
        self._new_cmd(np.flatnonzero(self.t > self.next_cmd))
        foot = sens[:, -1, :12].reshape(n, 4, 3)
        slip = np.nan_to_num(np.linalg.norm((foot - self.foot)[..., :2], axis=2) / DT) * self.touch
        self.foot = foot
        self.h = self.pos[:, 2] - self.ground(foot[..., 0], foot[..., 1]).mean(1)
        up = self.Rm[:, 2, 2]
        bad = (self.h < .018) | (up < .6) | ~np.isfinite(self.state).all(1) | (np.abs(self.pos[:, :2]) > 2.4).any(1)
        self.fell = (self.h < .018) | (up < .6) | ~np.isfinite(self.state).all(1)
        self.vf += DT / .2 * (np.stack([self.vb[:, 0], self.vb[:, 1], self.w[:, 2]], 1) - self.vf)
        e2 = ((self.cmd[:, :2] - self.vf[:, :2]) ** 2).sum(1)
        T = dict(lin=np.exp(-e2 / .0010), yaw=np.exp(-(self.cmd[:, 2] - self.vf[:, 2]) ** 2 / .06), alive=1.0,
                 level=(self.Rm[:, 2, :2] ** 2).sum(1), height=(self.h - kin.STAND) ** 2, lin_z=self.vb[:, 2] ** 2, ang=(self.w[:, :2] ** 2).sum(1),
                 power=self.power, rate=((a - self.last) ** 2).sum(1), act=(a ** 2).sum(1), slip=np.minimum(slip, .5).mean(1),
                 clash=(np.abs(self.ref + ACT * a - self.target) > 1e-6).mean(1))
        self.terms = T
        rew = np.nan_to_num(sum(W[k] * T[k] for k in W) * DT)
        rew = np.where(self.fell, rew - 3, rew).astype(np.float32)
        out = bad | (self.t >= EPISODE)
        self.last = a.copy()
        self.ep_ret += rew
        self.ep_len += 1
        self._plan()
        obs = self._obs()
        infos = [{} for _ in range(n)]
        if out.any():
            idx = np.flatnonzero(out)
            for i in idx:
                infos[i] = {"terminal_observation": np.nan_to_num(obs[i]), "TimeLimit.truncated": bool(not self.fell[i]), "fell": bool(self.fell[i]),
                            "episode": {"r": float(self.ep_ret[i]), "l": int(self.ep_len[i]), "t": time.time()}}
            self._reset(idx)
            self.ep_ret[idx], self.ep_len[idx] = 0, 0
            self._plan()
            obs[idx] = self._obs()[idx]
        return obs, rew, out, infos

    def _obs(self):
        g = np.einsum("nji,nj->ni", self.Rm, self.grav) + self.noise[:, :3]
        w = self.w + self.noise[:, 3:]
        q, qd = self.q, self.qd
        if self.randomize:
            w = w + self.rng.normal(0, .03, w.shape)
            q, qd = q + self.rng.normal(0, .004, q.shape), qd + self.rng.normal(0, .1, qd.shape)
        ph = 2 * np.pi * self.phase
        return np.concatenate([g, w * .3, self.cmd / VMAX, np.sin(ph)[:, None], np.cos(ph)[:, None], (q - self.ref) * 5, qd * .2, self.last], 1).astype(np.float32)

    def close(self):
        self.pool.close()

    def get_attr(self, name, indices=None):
        return [getattr(self, name, None)] * self.num_envs

    def set_attr(self, name, value, indices=None):
        setattr(self, name, value)

    def env_method(self, method, *args, indices=None, **kw):
        return [getattr(self, method)(*args, **kw)]

    def env_is_wrapped(self, cls, indices=None):
        return [False] * self.num_envs
