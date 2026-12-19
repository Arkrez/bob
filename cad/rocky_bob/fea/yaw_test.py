"""Stress test of the hip-yaw joint (hip pod + coxa) under Bob's leg loads.

Load cases are foot forces in the coxa frame at the standing pose (rl/spec.py STAND), robot mass from the URDF:
  walk  : 1.0 x weight up (two-leg support x2 dynamic)
  side  : 1.0 x weight up + 0.5 x weight sideways (strafe / turn / foot slip)
  fall  : 3.0 x weight up (drop onto the legs)
The femur's load reaches the coxa through the hip-pitch servo case, so it is applied as a remote load on the
pitch pocket's faces. The coxa is held where the yaw servo holds it: under the horn cheek (arm footprint, arm
screw holes) and, if `idler` is True, at the idler pivot. Its reactions are then put back into the hip pod
(through the yaw servo case into its pocket, and the pivot into its floor), which is held on its mounting plate.

Run: python yaw_test.py [variant ...]
"""

import math
import sys

import numpy as np

sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[1]))
import fea  # noqa: E402
import leg as L  # noqa: E402

MASS = 2.72          # kg, sum of URDF link masses
G = 9.81
W = MASS * G
STAND = (0.0, 0.75, 1.05)
PJ = np.array([L.L1, 0.0, 0.0])          # hip-pitch joint in the coxa frame


def foot_point(q=STAND, yt=-1.5):
    a1 = q[1]
    a2 = q[1] + q[2]
    knee = PJ + L.L2 * np.array([math.cos(a1), 0, -math.sin(a1)])
    return knee + L.L3 * np.array([math.cos(a2), 0, -math.sin(a2)]) + np.array([0, yt, 0])


CASES = {
    "walk": np.array([0, 0, 1.0]) * W,
    "side": np.array([0, 0.5, 1.0]) * W,
    "fall": np.array([0, 0, 3.0]) * W,
}

# print orientation "up" in each part's frame (tension along it pulls layers apart)
UP = {"coxa": (0, 1, 0), "hip_pod": (1, 0, 0)}


# ---------------------------------------------------------------- face selectors (leg frame, mm)
def pitch_pocket(x):
    """Faces of the hip-pitch servo pocket in the coxa: walls, floor and tab ledges."""
    return ((x[0] > L.L1 - 30.8) & (x[0] < L.L1 + 10.8) & (np.abs(x[2]) < 10.8)
            & (x[1] > -21.8) & (x[1] < 5.6))


def horn_support(x, horn_r=7.5, z0=L.G_HORN):
    """Coxa yaw cheek: where the servo arm bears (underside of the horn cheek over the arm, and its screw holes)."""
    under = (np.abs(x[2] - z0) < 0.05) & (x[0] > -8) & (x[0] < L.ARM_L - 7.5 + 7.5) & (np.abs(x[1]) < horn_r + 0.4)
    holes = np.zeros(x.shape[1], bool)
    for d in L.ARM_HOLES:
        holes |= (np.hypot(x[0] - d, x[1]) < L.M3_CLEAR / 2 + 0.05) & (x[2] > z0)
    return under | holes


def idler_support(x, z_top=-L.G_IDLER, r=L.M3_CLEAR / 2 + 0.05):
    return (np.hypot(x[0], x[1]) < r) & (x[2] < z_top)


def yaw_pocket(x):
    """Faces of the yaw servo pocket in the hip pod (servo x -> -x, so case spans x -30.6..10.6)."""
    return ((x[0] > -30.8) & (x[0] < 10.8) & (np.abs(x[1]) < 10.8) & (x[2] > -21.8) & (x[2] < 5.6))


def plate_back(x):
    return np.abs(x[0] - L.HIP_PLATE_X) < 0.05


def plate_holes(x):
    m = np.zeros(x.shape[1], bool)
    for y, z in L.HIP_HOLES:
        m |= (np.hypot(x[1] - y, x[2] - z) < L.M3_CLEAR / 2 + 0.05) & (x[0] < L.HIP_PLATE_X + 4.1)
    return m


def hip_pod_pivot(x, z_top=-L.G_IDLER + 5):
    return (np.hypot(x[0], x[1]) < L.M3_CLEAR / 2 + 0.05) & (x[2] < z_top) & (x[2] > -L.G_IDLER - 0.1)


def spline_moment(rc):
    """Bending moment the horn reaction puts on the spline, about the arm's mid-plane (N m)."""
    F, Mo = rc.reactions["horn"]
    p = np.array([0, 0, L.G_HORN - L.ARM_T / 2])
    return float(np.linalg.norm((Mo - np.cross(p, F))[:2]) / 1000)


def run(coxa, hip_pod, h=2.5, idler=False, sel=None, label="stock", models=None):
    """Returns {case: (coxa Result, hip pod Result)}. Pass models=(coxa Model, hip pod Model) to reuse meshes."""
    sel = sel or {}
    foot = foot_point()
    mc, mh = models or (fea.Model(fea.mesh_shape(coxa, h)), fea.Model(fea.mesh_shape(hip_pod, h)))
    fixed = {"horn": sel.get("horn", horn_support)}
    if idler:
        fixed["idler"] = sel.get("idler", idler_support)
    rcs = mc.solve(fixed, [[(sel.get("pitch_pocket", pitch_pocket), F, np.cross(foot - PJ, F), PJ)]
                           for F in CASES.values()])
    hcases = []
    for rc in rcs:
        Fh, Mh = rc.reactions["horn"]
        loads = [(sel.get("yaw_pocket", yaw_pocket), -Fh, -Mh, (0, 0, 0))]
        if idler:
            Fi, Mi = rc.reactions["idler"]
            loads.append((sel.get("pod_pivot", hip_pod_pivot), -Fi, -Mi, (0, 0, 0)))
        hcases.append(loads)
    rhs = mh.solve({"plate": plate_back, "bolts": plate_holes}, hcases)
    out = {}
    for case, rc, rh in zip(CASES, rcs, rhs):
        out[case] = (rc, rh)
        Fh = rc.reactions["horn"][0]
        print(f"{label:>10} {case:>5}: coxa vm {rc.peak():6.1f} MPa, layer {rc.peak(rc.snn(UP['coxa'])):6.1f} | "
              f"hip pod vm {rh.peak():6.1f}, layer {rh.peak(rh.snn(UP['hip_pod'])):6.1f} | "
              f"horn force {np.linalg.norm(Fh):5.0f} N, spline bending {spline_moment(rc):4.1f} N m"
              + (f", idler {np.linalg.norm(rc.reactions['idler'][0]):4.0f} N" if idler else ""), flush=True)
    return out, (mc, mh)


if __name__ == "__main__" and len(sys.argv) == 1:
    parts, _ = L.build()
    _, models = run(parts["coxa"][1], parts["hip_pod"][1], idler=False, label="stock")
    run(None, None, idler=True, label="stock+idl", models=models)


# ---------------------------------------------------------------- selectors for yaw_variants.py
def new_selectors(kind):
    import joint_variants as J
    v = J.A if kind == "bearing" else J.B
    if kind == "bearing":
        def idler(x):   # bearing seat: bore and the lip it sits on
            return (np.hypot(x[0], x[1]) < J.BRG_SEAT / 2 + 0.05) & (x[2] < v.idler_in + 0.05) & (x[2] > v.idler_in - J.BRG_W - 0.05)
    else:
        def idler(x):   # 6.2 mm bore the shoulder runs in
            return (np.hypot(x[0], x[1]) < 3.15) & (x[2] < v.idler_in + 0.05)

    def pod_pivot(x):   # M5 hole (bolt shear) and the face the washer / shoulder clamps on
        r = np.hypot(x[0], x[1])
        return ((r < J.M5_CLEAR / 2 + 0.05) & (x[2] < -23)) | ((np.abs(x[2] - J.COXA_BOT) < 0.05) & (r < 5.0))
    return {"idler": idler, "pod_pivot": pod_pivot}


def run_new(kind, h=3.0):
    import yaw_variants as YV
    return run(YV.coxa(kind), YV.hip_pod(), h=h, idler=True, sel=new_selectors(kind), label=f"yaw_{kind}")


if __name__ == "__main__" and len(sys.argv) > 1:
    for k in sys.argv[1:]:
        run_new(k)
