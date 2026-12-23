"""Layout choice and joint sizing: quasi-static foot loads, stability margin and joint torques.

    python sizing.py        # prints the tables in README.md

Compares  A) six legs, the front two let go of the ground and work the tool   and
          B) six legs that all stay on the ground plus two arms.
"""
import json
import pathlib
from math import cos, radians, sin

import numpy as np

import params as P

G = 9.81
_m = json.loads((pathlib.Path(__file__).parent / "mass.json").read_text())       # written by build.py
BODY, BODY_X = _m["bodies"]["base"]["mass"], _m["bodies"]["base"]["com"][0] * 1000
LEG, ARM = _m["leg"], _m["arm"]


def feet(shift=0.0, front=True):
    out = {}
    for k, (x, y, a) in P.LEGS.items():
        for s, n in ((1, "L"), (-1, "R")):
            out[k + n] = np.array([x + P.STAND_R * cos(radians(a)) + shift, s * (y + P.STAND_R * sin(radians(a)))])
    return out


def margin(pts, c):
    """Distance from c to the nearest edge of the convex support polygon (negative = tips over)."""
    pts = np.array(pts)
    m = pts.mean(0)
    pts = pts[np.argsort(np.arctan2(*(pts - m).T[::-1]))]
    best = np.inf
    hull = [p for p in pts]
    changed = True
    while changed and len(hull) > 3:
        changed = False
        for i in range(len(hull)):
            a, b, c2 = hull[i - 1], hull[i], hull[(i + 1) % len(hull)]
            if np.cross(np.append(b - a, 0), np.append(c2 - b, 0))[2] <= 0:
                hull.pop(i); changed = True; break
    for i in range(len(hull)):
        a, b = hull[i], hull[(i + 1) % len(hull)]
        e = (b - a) / np.linalg.norm(b - a)
        best = min(best, e[0] * (c - a)[1] - e[1] * (c - a)[0])
    return best


def loads(pts, c, W):
    """Least-norm vertical forces that balance weight W at c."""
    A = np.vstack([np.ones(len(pts)), np.array(pts).T])
    return np.linalg.pinv(A) @ (W * np.array([1, c[0], c[1]]))


def com(tool, arms):
    m = [(BODY, BODY_X)] + [(2 * LEG, x + 150 * cos(radians(a))) for x, _, a in P.LEGS.values()]
    if arms:
        m.append((2 * ARM, P.ARM[0] + 190))
        front = P.ARM[0]
    else:
        front = P.LEGS["F"][0]
    if tool:
        t = P.TOOLS[tool]
        m.append((t["mass"], front + 330))      # tool balanced between the two claws
    M = sum(a for a, _ in m)
    return M, np.array([sum(a * x for a, x in m) / M, 0.0])


def report():
    print(f"stand: foot {P.STAND_R:.0f} mm from the yaw axis, pitch axis {P.STAND_H:.0f} mm up")
    print("\nlayout | tool | mass kg | CoM x mm | margin standing | worst margin with the walking set lifted (mm)")
    for name, arms in (("A front legs as arms", False), ("B legs + arms", True)):
        for tool in ("trimmer", "hedge", "polesaw"):
            M, c = com(tool, arms)
            best = None
            for shift in range(-20, 101, 10):    # body leaned back over its feet
                f = feet(shift)
                names = [n for n in f if arms or n[0] != "F"]
                if not arms:      # let the middle feet reach forward as far as the yaw range allows (30 deg)
                    x, y, a = P.LEGS["M"]
                    for s, n in ((1, "ML"), (-1, "MR")):
                        f[n] = np.array([x + P.STAND_R * cos(radians(a - 30)) + shift, s * (y + P.STAND_R * sin(radians(a - 30)))])
                stand = margin([f[n] for n in names], c)
                sets = [["FL", "MR", "RL"], ["FR", "ML", "RR"]] if arms else [[n for n in names if n != q] for q in names]
                walk = min(margin([f[n] for n in s], c) for s in sets)
                if best is None or walk > best[1]:
                    best = (stand, walk, shift)
            print(f"{name} | {tool} | {M:.1f} | {c[0]:.0f} | {best[0]:.0f} | {best[1]:.0f} (feet {best[2]:+d} mm)")

    M, c = com("polesaw", True)
    f = feet(60)
    r_pitch = (P.STAND_R - P.L_COXA) / 1000
    print(f"\nB with the pole saw, {M:.1f} kg")
    for gait, sets, duty in (("tripod (3 down)", [["FL", "MR", "RL"], ["FR", "ML", "RR"]], 0.5),
                             ("one at a time (5 down)", [[n for n in f if n != q] for q in f], 5 / 6),
                             ("standing", [list(f)], 1.0)):
        top = {n: 0.0 for n in f}; sq = {n: 0.0 for n in f}
        for s in sets:
            F = loads([f[n] for n in s], c, M * G)
            for n, v in zip(s, F):
                top[n] = max(top[n], v); sq[n] += v * v / len(sets)
        n = max(top, key=top.get)
        rms = max(sq.values()) ** 0.5
        print(f"  {gait}: worst foot {top[n]:.0f} N ({n}); pitch joint {top[n] * r_pitch:.1f} N·m peak, {rms * r_pitch:.1f} rms "
              f"({P.PITCH.name} {P.PITCH.rated}/{P.PITCH.peak})")
    push = P.TOOLS["mower"]["force"]
    Mw, _ = com(None, True)
    print(f"\nmower push {push:.0f} N: needs grip mu {push / (Mw * G):.2f}; yaw torque "
          f"{push / 3 * P.STAND_R / 1000:.1f} N·m with 3 feet down, {push / 5 * P.STAND_R / 1000:.1f} with 5 "
          f"(RS02 {P.YAW.rated}/{P.YAW.peak})")
    t = P.TOOLS["polesaw"]
    span = t["grips"][1] - t["grips"][0]
    lever = t["length"] - t["com"]
    couple = t["force"] * lever / span
    for reach, tag in ((0.20, "claw close in"), (0.32, "claw further out")):
        w = t["mass"] * G / 2 + couple
        print(f"pole saw, {t['force']:.0f} N at the bar, {tag}: claw {w:.0f} N, shoulder {w * reach + ARM * G * 0.18:.0f} N·m "
              f"(RS03 {P.ARM_PITCH.rated}/{P.ARM_PITCH.peak})")
    t = P.TOOLS["trimmer"]
    f = t["force"] * (t["length"] - t["grips"][0]) / (t["grips"][1] - t["grips"][0])
    print(f"trimmer, {t['force']:.0f} N sideways at the string: {f:.0f} N sideways on the front claw, arm yaw {f * 0.4:.0f} N·m "
          f"(RS02 {P.YAW.peak} peak, RS06 {P.ARM_YAW.peak})")
    cost()


def cost():
    """Actuators at list price, plus ESTIMATES for the rest."""
    n = {}
    for a, k in ((P.YAW, 6), (P.PITCH, 6), (P.KNEE, 8), (P.ARM_YAW, 2), (P.ARM_PITCH, 2)):
        n[a] = n.get(a, 0) + k
    print("\nactuators")
    tot = 0
    for a, k in n.items():
        tot += a.price * k
        print(f"  {k:2d} x {a.name} at ${a.price:.0f} = ${a.price * k:,.0f}")
    print(f"  {sum(n.values())} actuators ${tot:,.0f}")
    rest = {"6061 plate, bar and 30 mm tube": 260, "bearings (16 x 6805, 8 x 6808, 8 x 6804)": 110, "T-slot rail, posts, screws": 120,
            "CAN adapters, bleeder module, power board": 320, "fuse, contactor, e-stop, EGO dock, 48 to 12/5 V converters": 180,
            "Pi 5, IMU, 2 cameras": 230, "PETG-CF and TPU": 90}
    for k, v in rest.items():
        print(f"  {k}: ~${v}")
    print(f"  total about ${tot + sum(rest.values()):,.0f} without shipping, tax, EGO packs or tools")
    big = {k: v["size"] for k, v in _m["parts"].items()}
    print("\nmilled parts against the Carvera's 360 x 240 x 140 mm")
    for k in ("coxa_plate", "coxa_plate_arm", "coxa_lug_top", "coxa_lug_bottom", "femur_drive", "femur_drive_arm", "femur_idle", "knuckle", "claw_block", "deck_top_front",
              "deck_top_rear", "deck_bottom_front", "deck_bottom_rear", "splice"):
        s = sorted(big[k], reverse=True)
        print(f"  {k:18s} {' x '.join(str(v) for v in s):24s} {'fits' if s[0] <= 360 and s[1] <= 240 and s[2] <= 140 else 'TOO BIG'}")


if __name__ == "__main__":
    report()
