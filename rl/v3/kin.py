"""Bob V3 kinematics and gait, vectorised over robots: limb IK (legs and arms share it), foot schedule, tool pose -> arm angles."""
import numpy as np

import model as M

GAITS = {  # per leg FL FR ML MR RL RR: phase offset; duty = share of the cycle on the ground
    "tripod": (np.array([0, .5, .5, 0, 0, .5]), 0.55),
    "tetrapod": (np.array([0, 2 / 3, 1 / 3, 0, 2 / 3, 1 / 3]), 0.68),     # 4+ feet down: used whenever a tool is held
}
PERIOD = {"tripod": 0.8, "tetrapod": 0.95}
LIFT = 0.07
_c, _s = np.cos(M.AZ), np.sin(M.AZ)
HOME = M.ROOT[:6] + np.stack([M.STAND_R * _c[:6] - M.Y_TUBE * _s[:6], M.STAND_R * _s[:6] + M.Y_TUBE * _c[:6],
                              np.full(6, -M.STAND_H + M.FOOT_R)], 1)


def ik(p, limb, l2, knee_up=True):
    """Tip position p (..., 3) in the base frame -> joint angles (..., 3) and a reach error in metres (0 = reachable).
    limb: indices (broadcast against p's leading shape); l2: length from knee to tip."""
    d = p - M.ROOT[limb]
    c, s = _c[limb], _s[limb]
    x, y = c * d[..., 0] + s * d[..., 1], -s * d[..., 0] + c * d[..., 1]
    r2 = x * x + y * y - M.Y_TUBE ** 2
    r = np.sqrt(np.maximum(r2, 1e-9))
    yaw = np.arctan2(y, x) - np.arctan2(M.Y_TUBE, r)
    yaw = (yaw + np.pi) % (2 * np.pi) - np.pi
    u, w = r - M.LC, d[..., 2]
    D2 = u * u + w * w
    cosk = (D2 - M.LF ** 2 - l2 ** 2) / (2 * M.LF * l2)
    ck = np.clip(cosk, -1, 1)
    k = np.arccos(ck) * np.where(knee_up, -1.0, 1.0)
    pitch = np.arctan2(w, u) - np.arctan2(l2 * np.sin(k), M.LF + l2 * np.cos(k))
    pitch = (pitch + np.pi) % (2 * np.pi) - np.pi
    D = np.sqrt(D2)
    err = np.maximum(D - (M.LF + l2), 0) + np.maximum(abs(M.LF - l2) - D, 0) + np.maximum(-r2, 0)
    return np.stack([yaw, pitch, k], -1), err


def fk(q, limb, l2):
    """Joint angles (..., 3) -> tip position in the base frame, and the forearm's direction."""
    a = M.AZ[limb] + q[..., 0]
    e = q[..., 1] + q[..., 2]
    r = M.LC + M.LF * np.cos(q[..., 1]) + l2 * np.cos(e)
    z = M.LF * np.sin(q[..., 1]) + l2 * np.sin(e)
    ca, sa = np.cos(a), np.sin(a)
    p = M.ROOT[limb] + np.stack([r * ca - M.Y_TUBE * sa, r * sa + M.Y_TUBE * ca, z], -1)
    return p, np.stack([np.cos(e) * ca, np.cos(e) * sa, np.sin(e)], -1)


def feet(phase, cmd, offset, duty, period, lean, drop=0.0):
    """Foot targets in the base frame. phase (n,), cmd (n, 3), offset (n, 6), duty/period/lean (n,). -> (n, 6, 3), swing (n, 6)"""
    n = len(phase)
    ph = (phase[:, None] + offset) % 1.0
    duty, period = duty[:, None], period[:, None]
    swing = ph >= duty
    s = np.where(swing, (ph - duty) / (1 - duty), ph / duty)
    sm = s * s * (3 - 2 * s)
    amp = np.where(swing, -0.5 + sm, 0.5 - s)                 # +0.5 front of the stride, -0.5 back
    home = np.broadcast_to(HOME, (n, 6, 3)).copy()
    home[..., 0] += lean[:, None]
    home[..., 2] -= np.reshape(drop, (-1, 1))
    vx = cmd[:, None, 0] - cmd[:, None, 2] * home[..., 1]
    vy = cmd[:, None, 1] + cmd[:, None, 2] * home[..., 0]
    moving = np.clip(np.linalg.norm(cmd * [1, 1, .4], axis=1) / 0.06, 0, 1)[:, None]
    travel = period * duty
    home[..., 0] += amp * vx * travel
    home[..., 1] += amp * vy * travel
    home[..., 2] += np.where(swing, LIFT * np.sin(np.pi * s), 0.0) * moving
    return home, swing & (moving > 0.5)


def shaft(pose):
    """Tool pose (..., 5): rear-ball x y z, shaft pitch (up +), shaft yaw -> rear ball, unit direction, in the level base frame."""
    p, y = pose[..., 3], pose[..., 4]
    return pose[..., :3], np.stack([np.cos(p) * np.cos(y), np.cos(p) * np.sin(y), np.sin(p)], -1)


def arms(rear, direction, spacing, up):
    """Joint angles (..., 6) of the left (rear ball) and right (front ball) arm, and a cost (0 = reachable, inside limits).
    up (..., 2): which way each elbow bends. It stays fixed per tool so the arms never flip while they work."""
    out, bad = [], 0.0
    for k, (limb, p) in enumerate(((6, rear), (7, rear + direction * spacing[..., None]))):
        q, e = ik(p, limb, M.LA, up[..., k])
        lim = np.maximum(M.JLO_ARM + .05 - q, 0).sum(-1) + np.maximum(q - M.JHI_ARM + .05, 0).sum(-1)
        _, f = fk(q, limb, M.LA)
        cone = np.maximum(np.abs((f * direction).sum(-1)) - np.sin(np.radians(50)), 0)       # shaft may tilt 50 deg in the cup
        out.append(q)
        bad = bad + 20 * e + lim + cone
    return np.concatenate(out, -1), bad
