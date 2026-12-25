"""Turn the CAD export (built.json, saved by the 3D Builds build of cad/crab/project; not in the repo) into what the simulator needs:
links.json (mass, centre and inertia of each link) and mesh/*.stl (one per link and colour, for pictures).

    python links.py path/to/built.json

CAD axes: face toward -Y. Simulator axes: face toward +X, left +Y, up +Z, metres.
Legs are identical, so only the CAD's front-left leg ("fr": seen from the front it is on the right) is exported.
"""
import base64
import json
import pathlib
import struct
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
TO_SIM = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])
PRINTED = .68          # weight as printed (infill) over weight as solid plastic, from the CAD tool's own estimate
EXTRAS = [("wires, screws, nuts", .060, (0, 0, 10)), ("charging coil and pad electronics", .030, (0, 0, -20)),
          ("camera", .005, (0, -70, 5)), ("IMU, 5 V converter, switch", .020, (0, 50, 22))]      # not in the CAD; CAD mm
LEG = "fr"


def arrays(s):
    a = lambda k, t: np.frombuffer(base64.b64decode(s[k]), t)
    return a("positions", "<f4").reshape(-1, 3).astype(float), a("indices", "<u4").reshape(-1, 3)


def props(v, f):
    """Volume, centroid and inertia (unit density, about the centroid) of a closed mesh."""
    a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    d = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6
    V = d.sum()
    com = ((a + b + c) * d[:, None]).sum(0) / 4 / V
    a, b, c = a - com, b - com, c - com
    s = a + b + c
    C = (np.einsum("i,ij,ik->jk", d, a, a) + np.einsum("i,ij,ik->jk", d, b, b) + np.einsum("i,ij,ik->jk", d, c, c) + np.einsum("i,ij,ik->jk", d, s, s)) / 20
    return V, com, np.trace(C) * np.eye(3) - C


def stl(path, tris):
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]
    r = np.zeros(len(tris), np.dtype([("f", "<f4", 12), ("a", "<u2")]))
    r["f"] = np.concatenate([n[:, None], tris], 1).reshape(-1, 12)
    path.write_bytes(b"\0" * 80 + struct.pack("<I", len(tris)) + r.tobytes())


def main(src):
    d = json.load(open(src))
    shapes = {k: arrays(s) for k, s in d["shapes"].items()}
    links = {"base": [], "hip": [], "thigh": [], "shin": []} | {f"{p}_{a}": [] for a in "rl" for p in ("shoulder", "upper", "palm", "thumb")}
    arm = {"shoulder": "shoulder", "raise_servo": "shoulder", "upper_arm": "upper", "palm": "palm", "elbow_servo": "palm", "claw_servo": "palm",
           "palm_pad": "palm", "thumb": "thumb", "thumb_pad": "thumb"}
    where = {"hip": "hip", "lift_servo": "hip", "yaw_horns": "hip", "thigh": "thigh", "lift_horns": "thigh", "knee_horns": "thigh",
             "shin": "shin", "knee_servo": "shin", "foot": "shin"}
    M = {}
    for b in d["bodies"]:
        name = b["id"].split("#")[-1]
        T = np.array(b["matrix"], float).reshape(4, 4)
        T = T.T if abs(T[3, :3]).sum() > 1e-9 else T
        M[name] = T
        part, _, leg = name.rpartition("_")
        if leg in ("fr", "fl", "mr", "ml", "rr", "rl") and part in where:
            if leg == LEG:
                links[where[part]].append((b, T))
        elif leg in ("r", "l") and part in arm:
            links[f"{arm[part]}_{leg}"].append((b, T))
        else:
            links["base"].append((b, T))
    # link frames in CAD mm: the joint's point, x outward along the leg
    frame = {"base": np.eye(4), "hip": M["hip_" + LEG], "thigh": M["thigh_" + LEG], "shin": M["shin_" + LEG]}
    # arm link frames: x along the arm, y to the robot's left, z up. The CAD's right-hand arm ("r", seen from the front) is at the robot's left
    for link, part in (("shoulder", "shoulder"), ("upper", "upper_arm"), ("palm", "palm"), ("thumb", "thumb")):
        frame[link + "_r"] = M[part + "_r"]
        frame[link + "_l"] = np.diag([-1, 1, 1, 1]) @ M[part + "_r"] @ np.diag([1, -1, 1, 1])
    out, mesh = {}, HERE / "mesh"
    mesh.mkdir(exist_ok=True)
    for old in mesh.glob("*.stl"):
        old.unlink()
    for link, items in links.items():
        F = np.linalg.inv(frame[link])
        parts, col = [], {}
        for b, T in items:
            v, f = shapes[b["shape"]]
            G = F @ T
            v = v @ G[:3, :3].T + G[:3, 3]
            f = f[:, ::-1] if np.linalg.det(G[:3, :3]) < 0 else f
            if link == "base":
                v = v @ TO_SIM.T
            V, c, I = props(v, f)
            m = b["grams"] / 1000 * (1 if b["statesMass"] else PRINTED)
            parts.append((m, c / 1000, I / V * m * 1e-6))
            col.setdefault(b["color"], []).append(v[f] / 1000)
        if link == "base":
            parts += [(m, TO_SIM @ np.array(p) / 1000, np.eye(3) * m * 4e-4) for _, m, p in EXTRAS]
        m = sum(p[0] for p in parts)
        c = sum(p[0] * p[1] for p in parts) / m
        I = sum(p[2] + p[0] * (np.dot(p[1] - c, p[1] - c) * np.eye(3) - np.outer(p[1] - c, p[1] - c)) for p in parts)
        vis = []
        for i, (k, t) in enumerate(col.items()):
            stl(mesh / f"{link}_{i}.stl", np.concatenate(t))
            vis.append([f"{link}_{i}", k])
        out[link] = dict(mass=m, com=c.tolist(), inertia=I.tolist(), visual=vis)
        print(f"{link:10s} {m * 1000:7.1f} g  com {np.round(c * 1000, 1)} mm")
    out["total"] = out["base"]["mass"] + 6 * sum(out[k]["mass"] for k in ("hip", "thigh", "shin")) + sum(v["mass"] for k, v in out.items() if k[-2:] in ("_r", "_l"))
    print("total", round(out["total"], 3), "kg")
    json.dump(out, open(HERE / "links.json", "w"), indent=1)


main(sys.argv[1])
