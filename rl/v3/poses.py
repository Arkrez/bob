"""Tool poses both arms can hold: sampled, checked for reach, joint limits, cup tilt, static torque and clearance.

    python poses.py             # writes poses.npz and prints each tool's working envelope
"""
import pathlib

import numpy as np

import kin
import model as M
from model import P

HERE = pathlib.Path(__file__).resolve().parent
# working-end height above the ground (m) and shaft pitch (deg): what each job needs
WORK = {"trimmer": ((0.03, 0.10), (-50, -10)), "blower": ((0.05, 0.60), (-45, 10)),
        "hedge": ((0.35, 1.60), (-25, 70)), "polesaw": ((1.0, 3.0), (15, 75))}


YAW = {"polesaw": (-1.6, -.4), "hedge": (-1.6, .4)}     # the long pole is worked side-on (to the right), so its tail passes in front of the body
RAISE = {"polesaw": 0.05}          # stands this much taller with the tool (m), so the pole's tail clears the grass


def hips(tool):
    return M.STAND_H + RAISE.get(tool, 0.0)


def spacing(tool):
    g = P.TOOLS[tool]["grips"]
    return g[1] - g[0]


def head_offset(tool):
    return P.TOOLS[tool]["length"] - P.TOOLS[tool]["grips"][0]


def _links(q, limb, tip, n=7):
    """Points along the femur and the tibia/forearm centre lines (..., 2n, 3) in the base frame."""
    a = M.AZ[limb] + q[..., 0]
    e = q[..., 1] + q[..., 2]
    s = np.linspace(0, 1, n)
    r1, z1 = M.LC + s * M.LF * np.cos(q[..., 1, None]), s * M.LF * np.sin(q[..., 1, None])
    r2, z2 = r1[..., -1:] + s * tip * np.cos(e[..., None]), z1[..., -1:] + s * tip * np.sin(e[..., None])
    r, z = np.concatenate([r1, r2], -1), np.concatenate([z1, z2], -1)
    off = np.where(np.arange(2 * n) < n, 0, M.Y_TUBE)
    c, d = np.cos(a)[..., None], np.sin(a)[..., None]
    return M.ROOT[limb] + np.stack([r * c - off * d, r * d + off * c, z], -1)


def _front_legs():
    """Front legs standing, and at the front and inner ends of their stride."""
    out = []
    for dx, dy in ((.08, 0), (.20, 0), (.14, -.08)):
        q, _ = kin.ik(kin.HOME[:2] + np.array([[dx, dy, 0], [dx, -dy, 0]]), np.arange(2), M.LT)
        out += [_links(q[k:k + 1], k, M.LT)[0] for k in (0, 1)]
    return np.concatenate(out)


def arms_clear(tool, q):
    """The arms keep their centre lines 115 mm from each other and 100 mm from the front legs anywhere in their stride, and the elbows stay off the grass."""
    L, R = _links(q[:, :3], 6, M.LA - .05), _links(q[:, 3:], 7, M.LA - .05)
    legs = _front_legs()
    gap = lambda A, B: np.linalg.norm(A[:, :, None] - B[:, None], axis=-1).min((1, 2))
    ok = gap(L, R) > .115
    for A in (L, R):
        ok &= (gap(A, np.broadcast_to(legs, (len(q),) + legs.shape)) > .10) & (A[..., 2].min(1) + hips(tool) > .085)
    return ok


def check(tool, pose, up):
    t = P.TOOLS[tool]
    rear, d = kin.shaft(pose)
    sp = np.full(len(pose), spacing(tool))
    q, bad = kin.arms(rear, d, sp, np.broadcast_to(np.asarray(up, bool), (len(pose), 2)))
    ok = bad < 1e-6
    # shaft and pack stay clear of the shell (top 0.135 m above the hips plus eyes) and of the front of the hull
    for a in np.linspace(-t["grips"][0], 0.9 * (t["length"] - t["grips"][0]), 15):
        p = rear + d * a
        rad = 0.075 if a < -t["grips"][0] + 0.2 else 0.03
        over = (p[:, 0] < 0.34) & (np.abs(p[:, 1]) < 0.22)
        ok &= ~(over & (p[:, 2] < 0.145 + rad))
        front = (p[:, 0] < 0.40) & (np.abs(p[:, 1]) < 0.13)
        ok &= ~(front & (np.abs(p[:, 2]) < 0.06 + rad))
        ok &= ~((p[:, 0] < 0.46) & (np.abs(p[:, 1]) > 0.2) & (p[:, 2] < 0.20))      # nor touches the front knees
        ok &= p[:, 2] + hips(tool) > 0.04 + rad          # the pack end stays off the grass
    idx = np.flatnonzero(ok)
    if len(idx):
        ok[idx] = arms_clear(tool, q[idx])
    # static shoulder torque of each arm (continuous rating; 1.5 x for the pole saw, whose cuts are short): its share of the tool plus the arm itself
    share_f = (t["com"] - t["grips"][0]) / spacing(tool)          # above 1: the balance point is ahead of both claws, the rear one pulls down
    tau = []
    for i, (limb, sh) in enumerate(((6, 1 - share_f), (7, share_f))):
        a = q[:, 3 * i:3 * i + 3]
        elbow = M.LF * np.cos(a[:, 1])
        tip = elbow + M.LA * np.cos(a[:, 1] + a[:, 2])
        tau.append(np.abs(9.81 * (sh * t["mass"] * tip + 1.08 * (0.6 * elbow) + 1.08 * (elbow + 0.5 * (tip - elbow)))))
    tau = np.max(tau, 0)
    return q, ok & (tau < (1.5 if tool == "polesaw" else 0.95) * P.ARM_PITCH.rated), tau


def path_ok(tool, a, b, up):
    """Is the straight move from pose a to each pose in b possible all the way?"""
    s = np.linspace(0, 1, 7)[None, :, None]
    p = (a[None, None] * (1 - s) + b[:, None] * s).reshape(-1, 5)
    return check(tool, p, up)[1].reshape(len(b), -1).all(1)


def sample(tool, n=400_000, seed=0):
    """Valid poses for the elbow setting that allows the most of them."""
    r = np.random.default_rng(seed)
    (h0, h1), (p0, p1) = WORK[tool]
    u = r.random((n, 5))
    yaw = YAW.get(tool, (-.4, .4))
    pitch = np.radians(p0 + u[:, 3] * (p1 - p0))
    head = h0 + u[:, 2] * (h1 - h0)
    z = head - hips(tool) - head_offset(tool) * np.sin(pitch)
    pose = np.stack([0.33 + .35 * u[:, 0], -.12 + .24 * u[:, 1], z, pitch, yaw[0] + (yaw[1] - yaw[0]) * u[:, 4]], 1)
    pose = pose[(z > -.25) & (z < .55)]
    best = None
    for up in ((0, 0), (0, 1), (1, 0), (1, 1)):
        q, ok, tau = check(tool, pose, up)
        if best is None or ok.sum() > len(best[0]):
            best = pose[ok], tau[ok], up
    return best


def main():
    out = {}
    for t in WORK:
        pose, tau, up = sample(t)
        rear, d = kin.shaft(pose)
        head = rear + d * head_offset(t)
        z = head[:, 2] + hips(t)
        r = np.random.default_rng(1)
        # even spread over head height
        bins = np.digitize(z, np.linspace(z.min(), z.max(), 21))
        w = 1 / np.bincount(bins)[bins]
        keep = r.choice(len(pose), min(3000, len(pose)), replace=False, p=w / w.sum())
        out[t], out[t + "_elbows"] = pose[keep].astype(np.float32), np.array(up)
        print(f"{t:8s} {len(pose):6d} poses, elbows {up} | head {z.min():.2f}..{z.max():.2f} m up, {head[:, 0].min():.2f}..{head[:, 0].max():.2f} m ahead of centre, "
              f"side {head[:, 1].min():+.2f}..{head[:, 1].max():+.2f} | shoulder {np.median(tau):.0f} N·m median, {tau.max():.0f} max")
    np.savez_compressed(HERE / "poses.npz", **out)


if __name__ == "__main__":
    main()
