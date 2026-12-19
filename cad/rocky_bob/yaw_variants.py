"""Stronger hip-yaw joint (hip pod -> coxa, joint1), shaped by the FEA in fea/yaw_test.py.

What the stress test found on the stock parts (1 x body weight on the foot, standing pose):
  * The servo spline carries the leg almost alone: the M3 idler pivot sits in a 3.4 mm hole, so until that slop
    is taken up the coxa hangs on the horn and the spline sees ~4 N m of bending.
  * The coxa's peak stress (~15-20 MPa walking, ~45 MPa in a 3 x weight landing; PLA yields near 50) sits at the
    root of the top (horn) cheek, where the 5 mm plate meets the web. That's where it breaks.
  * The hip pod itself is lightly loaded (~5 MPa).

The redesign, same kinematics:
  1. A real lower support, as in the hip-pitch variants: the hip pod floor is 8 mm thicker and holds an M5 nut;
     the coxa's lower cheek carries a 625-2RS bearing (kind "bearing") or runs on a 6 mm shoulder bolt
     ("journal"). The joint is now held top and bottom, 60 mm apart, and the spline only drives it.
  2. The top cheek is 9 mm at the axis, tapering up to 15 mm at the web, and 40 mm wide (was 5 and 32). The taper
     puts material where the bending moment is largest and prints without supports (the coxa prints web-side
     down, so the taper is a vertical face).
  3. The servo arm sits in a U-pocket (5 mm ribs round its sides and tip, 0.15 mm fit), and the arm screws sit
     in counterbores so the same M3 x 12 still reach 6 mm into the arm.
The coxa keeps the hip-pitch changes from joint_variants.py (thick floor with the M5 nut), so it pairs with
either femur A or B. Nothing threads into plastic.

Run: python yaw_variants.py  -> variants/yaw_<kind>/{hip_pod,coxa}.stl (print orientation) + .step
"""

import math

import cadquery as cq

import joint_variants as J
import leg as L
from leg import box, cyl, fuse, cut, place, PITCH, YAW

TOP_T0, TOP_T1 = 9.0, 15.0        # top cheek thickness at the axis / at the web
TOP_R = 20.0
# Glove fit for the yaw servo arm: the slot is as deep as the arm is thick, so the whole arm sits inside the cheek,
# and 0.15 mm round its sides and tip. Check ARM_W / ARM_L / ARM_T in leg.py against your arm with calipers.
GLOVE_DEPTH, GLOVE_FIT = L.ARM_T, 0.4   # 0.15 had to be forced on the 2026-12-16 test print: 0.5 mm wider overall
CBORE_R, CBORE_FLOOR = 3.3, 6.0   # arm screw counterbore, plastic left under the head
WINDOW = ((37.0, 63.0), (-33.0, 26.0), 6.0)   # web lightening window: x range, z range, corner radius


# Old (stock) hip pod: its floor ends at -G_IDLER with the M3 pivot nut trapped under the servo, so there is no M5
# to clamp a 625 bearing to. The "oldpod" coxa puts its bottom cheek back at the stock height and runs on a 4 mm
# shoulder screw with an M3 thread (shoulder 8 mm, thread ~4 mm): the shoulder seats hard on the pod floor, the thread
# goes into the old trapped nut, and the cheek turns on the 4 mm ground shoulder with no slop.
OLD_SHOULDER_L = 8.0


def yaw_variant(kind):
    if kind == "oldpod":
        inner = -L.G_IDLER - 0.3
        return J.Variant("yaw_oldpod", horn_t=TOP_T0, horn_r=TOP_R, rib_h=GLOVE_DEPTH, rib_t=3.0,
                         rib_clear=GLOVE_FIT, idler_in=inner, idler_out=-L.G_IDLER - OLD_SHOULDER_L, idler_r=18.0,
                         kind="journal", bore_r=2.1)
    v = J.A if kind == "bearing" else J.B
    return J.Variant(f"yaw_{kind}", horn_t=TOP_T0, horn_r=TOP_R, rib_h=GLOVE_DEPTH, rib_t=3.0, rib_clear=GLOVE_FIT,
                     idler_in=v.idler_in, idler_out=v.idler_out, idler_r=18.0, kind=kind)


def hip_pod():
    plate = box(L.HIP_PLATE_X, L.HIP_PLATE_X + 4, *L.HIP_PLATE_Y, *L.HIP_PLATE_Z)
    housing = box(L.TAB_CX - L.TAB_L / 2 - L.WALL, L.TAB_CX + L.TAB_L / 2 + L.WALL,
                  -J.HOUSING_HALF_W, J.HOUSING_HALF_W, J.COXA_BOT, L.TAB_TOP)
    mount_holes = [cyl(L.M3_CLEAR / 2, (L.HIP_PLATE_X - 1, y, z), (L.HIP_PLATE_X + 5, y, z)) for y, z in L.HIP_HOLES]
    hip = L.try_fillet(fuse(place(housing, YAW), plate), 2.0, "|Z")
    return cut(hip, *[place(t, YAW) for t in J.coxa_pocket()], *mount_holes)


def top_wedge():
    """Thickening on the top cheek: 9 mm at x = 8 rising to 15 mm at the web (x = 30), full cheek width."""
    z0 = L.G_HORN + TOP_T0
    pts = [(8, z0), (30, L.G_HORN + TOP_T1), (70, L.G_HORN + TOP_T1), (70, z0)]
    return (cq.Workplane("XZ", origin=(0, TOP_R, 0)).polyline(pts).close().extrude(2 * TOP_R).val())


def coxa(kind):
    v = yaw_variant(kind)
    top = L.G_HORN + TOP_T1
    housing = box(L.TAB_CX - L.TAB_L / 2 - L.WALL, L.TAB_CX + L.TAB_L / 2 + L.WALL,
                  -J.HOUSING_HALF_W, J.HOUSING_HALF_W, J.COXA_BOT, L.TAB_TOP)
    c = fuse(box(30, 70, J.COXA_BOT, 16, min(v.idler_out, J.COXA_BOT), top), place(housing, PITCH, (L.L1, 0, 0)))
    c = L.try_fillet(c, 3.0, "|Y")
    clear = cyl(26, (0, 0, v.idler_in), (0, 0, L.G_HORN))
    c = fuse(cut(c, clear), place(J.clevis(v, 70), YAW), top_wedge())
    holes = [cyl(4.5, (0, 0, L.G_HORN - 1), (0, 0, top + 1))]
    for d in L.ARM_HOLES:
        holes += [cyl(L.M3_CLEAR / 2, (d, 0, L.G_HORN - 1), (d, 0, top + 1)),
                  cyl(CBORE_R, (d, 0, L.G_HORN + CBORE_FLOOR), (d, 0, top + 1))]
    c = cut(c, *holes, place(J.arm_relief(v), YAW))
    c = cut(c, *[place(t, PITCH, (L.L1, 0, 0)) for t in J.coxa_pocket()])
    if WINDOW:
        # lightening window straight through the web (vertical as printed, so no supports): the FEA shows the web
        # core carries little, the top and bottom flanges and the side walls take the bending
        (x0, x1), (z0, z1), r = WINDOW
        z0 = min(v.idler_out, J.COXA_BOT) + 10.0     # keep a 10 mm bottom flange
        win = (cq.Workplane("XZ", origin=(0, 30, 0)).center((x0 + x1) / 2, (z0 + z1) / 2)
               .rect(x1 - x0, z1 - z0).extrude(80).edges("|Y").fillet(r).val())
        c = cut(c, win)
    return c


def coxa_print_pose(shape):
    return J.print_pose(shape)          # web/thick floor side (-y) down, pitch pocket up


def hip_pod_print_pose(shape):
    """Stands on its mounting plate (plate back face down), as the stock hip pod prints."""
    s = shape.rotate((0, 0, 0), (0, 1, 0), 90)     # -x (plate back) -> -z
    bb = s.BoundingBox()
    return s.translate(cq.Vector(-bb.xmin, -bb.ymin, -bb.zmin))


if __name__ == "__main__":
    out = J.HERE / "variants"
    hp = hip_pod()
    # Only "oldpod" is kept in the repo (Devon kept the stock hip pod, 2026-12-15). Pass bearing / journal on the
    # command line to regenerate the redesigned pod and those coxas for comparison.
    import sys
    for kind in sys.argv[1:] or ("oldpod",):
        d = out / f"yaw_{kind}"
        d.mkdir(parents=True, exist_ok=True)
        c = coxa(kind)
        parts = (("coxa", c, coxa_print_pose),) if kind == "oldpod" else (("coxa", c, coxa_print_pose), ("hip_pod", hp, hip_pod_print_pose))
        for nm, s, pose in parts:
            assert s.isValid(), (kind, nm)
            cq.exporters.export(pose(s), str(d / f"{nm}.stl"), tolerance=0.02, angularTolerance=0.1)
            cq.exporters.export(s, str(d / f"{nm}.step"))
        print(kind, f"coxa {c.Volume() / 1000:.1f} cm3, hip pod {hp.Volume() / 1000:.1f} cm3")
