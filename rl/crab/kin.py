"""Leg inverse kinematics and the footstep plan, vectorised over robots."""
import numpy as np

import model as M

OFFSET = np.array([0, .5, 0, .5, 0, .5])        # tripod: LF LR RM swing against LM RF RR
DUTY, PERIOD, LIFT = .55, .85, .022            # slow, low steps: a 0.62 s cycle drew almost twice the power
STAND = .062                                    # base height above the ground
_c, _s = np.cos(M.AZ), np.sin(M.AZ)
YAW0 = np.radians([4, 0, 0, -4, 0, 0])          # front legs rest mid-range
REACH = .097
HOME = M.ROOT + np.stack([REACH * np.cos(M.AZ + YAW0), REACH * np.sin(M.AZ + YAW0), np.full(6, -STAND + M.FOOT_R)], 1)


def ik(p):
    """Foot centres (..., 6, 3) in the base frame -> joint angles (..., 6, 3)."""
    d = p - M.ROOT
    x, y = _c * d[..., 0] + _s * d[..., 1], -_s * d[..., 0] + _c * d[..., 1]
    yaw = np.arctan2(y, x)
    u, w = np.hypot(x, y) - M.LC, d[..., 2] - M.LZ
    D2 = u * u + w * w
    k = -np.arccos(np.clip((D2 - M.LF ** 2 - M.LT ** 2) / (2 * M.LF * M.LT), -1, 1))
    lift = np.arctan2(w, u) - np.arctan2(M.LT * np.sin(k), M.LF + M.LT * np.cos(k))
    return np.clip(np.stack([yaw, lift, k], -1), M.LO, M.HI)


def feet(phase, cmd, height=0.0):
    """phase (n,), cmd (n, 3: forward, left m/s, turn rad/s) -> feet (n, 6, 3), swing (n, 6)."""
    ph = (phase[:, None] + OFFSET) % 1.0
    swing = ph >= DUTY
    s = np.where(swing, (ph - DUTY) / (1 - DUTY), ph / DUTY)
    amp = np.where(swing, -.5 + s * s * (3 - 2 * s), .5 - s)
    f = np.broadcast_to(HOME, (len(phase), 6, 3)).copy()
    vx, vy = cmd[:, None, 0] - cmd[:, None, 2] * f[..., 1], cmd[:, None, 1] + cmd[:, None, 2] * f[..., 0]
    go = np.clip(np.linalg.norm(cmd * [1, 1, .1], axis=1) / .02, 0, 1)[:, None]
    f[..., 0] += amp * vx * PERIOD * DUTY
    f[..., 1] += amp * vy * PERIOD * DUTY
    f[..., 2] += np.where(swing, LIFT * np.sin(np.pi * s), 0) * go - np.reshape(height, (-1, 1))
    return f, swing & (go > .5)
