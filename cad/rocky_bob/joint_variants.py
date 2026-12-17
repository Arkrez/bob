"""Stronger hip-pitch joint (coxa -> femur, joint3): two alternatives to the stock clevis in leg.py.

The stock joint hangs the femur on the servo's spline. The horn cheek (5 mm) takes the torque through two M3
screws and the idler side is a single M3 x 8 pivot running in a 3.4 mm plastic hole, so almost all of the
radial and bending load from the femur goes through the spline and the servo's output bearing.

Both variants make the idler side a real second support, so the femur is carried on two bearings one each side
of the servo and the spline is left to carry torque:

  A  "bearing": a 625-2RS ball bearing (5 x 16 x 5) pressed into a 8 mm idler cheek, clamped on an M5 x 16
     button-head bolt that screws into an M5 nut trapped in a thickened coxa floor. Horn cheek 7 mm.
  B  "journal": no bearing. An ISO 7379 shoulder bolt (6 mm shoulder x 8 mm, M5 thread) is the axle: the
     shoulder runs in a 6.2 mm bore through a 7.7 mm idler cheek and seats hard on the coxa, M5 nut trapped in the
     same thickened floor. The horn cheek is 8 mm, taller (R 19) and the servo arm sits in a deeper, tighter pocket
     (5 mm ribs, 0.15 mm clearance) so the cheek grips the arm instead of hanging on two screws.

Both: the coxa floor under the hip-pitch servo is 8 mm thicker (flat, so the coxa still prints pocket-up with no
supports under it) and holds the M5 nut in a side slot. The femur root gets a keel under it so it still prints flat
on the idler cheek, and the keel stiffens the root where the cheeks join the shin.

Nothing threads into plastic: the M5 goes into a hex nut, the shaft-end tab bolts (M3 x 30) still go into nuts,
now pushed up a hex tunnel to the old depth, and the horn screws thread into the aluminium arm.

Run:  python joint_variants.py      -> variants/<name>/{coxa,femur}.stl (print orientation), renders in variants/
"""

import math
import pathlib
from dataclasses import dataclass

import cadquery as cq

import leg as L
from leg import box, cyl, fuse, cut, hex_prism, place, PITCH, YAW

HERE = pathlib.Path(__file__).resolve().parent

FLOOR_EXTRA = 8.0                       # thicker coxa floor under the hip-pitch servo
COXA_BOT = -L.G_IDLER - FLOOR_EXTRA     # -34: new outside face (and print bed face) of the coxa
M5_CLEAR = 5.4
M5_NUT_AF = 8.2                         # 8 mm nut + clearance
M5_NUT_H = 4.3
M5_NUT_Z = (COXA_BOT + 1.7, COXA_BOT + 1.7 + M5_NUT_H)   # side-entry slot, out through the housing's -y side wall
M5_BLIND_TOP = -23.5                    # bolt hole stops 1.9 mm under the servo
FEMUR_R_CLEAR = 27.0
# 2026-12-15: the first glove coxas printed with the servo pocket too tight across the case (HD2522MG). The
# pocket gets W_EXTRA more room each side across the servo (0.6 -> 1.0 mm fit), and the housing walls grow by the
# same amount so they stay 3 mm thick.
W_EXTRA = 0.4
HOUSING_HALF_W = L.CASE_W / 2 + L.WALL + W_EXTRA
# 2026-12-16 test print: the servo's mounting ears caught at the pocket mouth. The ear slot is 1 mm longer
# (0.5 mm more past each ear end).
TAB_EXTRA = 0.5


# Real servo arm (25T aluminium clamp arm on the HD2522MG), from Devon's photos with a tape measure, 2026-12-15:
# round clamp hub ~15 mm across, a clamp screw across the hub behind the shaft whose head sticks out one side, and a
# ~7 mm wide arm with a round tip centred on the outer threaded hole (24 mm out). Holes at 20 and 24 mm are unchanged.
HUB_D = 15.0
ARM_TIP_W = 7.0
NECK_X = 11.0          # where the hub's fillet has run out into the straight arm
SCREW_RELIEF_HALF = 11.0   # half-width of the open hub end, so the clamp-screw head clears on either side


def arm_outline(c, z0, z1):
    """Solid matching the arm (servo frame, arm along -x) grown by clearance c, from z0 to z1. The hub end is open
    straight out past the hub (x > -2) and wide enough for the clamp-screw head."""
    tip_x = -L.ARM_HOLES[1]
    hw = ARM_TIP_W / 2 + c
    hub = cyl(HUB_D / 2 + c, (0, 0, z0), (0, 0, z1))
    arm = fuse(cyl(hw, (tip_x, 0, z0), (tip_x, 0, z1)), box(tip_x, -NECK_X + 0.01, -hw, hw, z0, z1))
    neck = (cq.Workplane("XY", origin=(0, 0, z0))
            .polyline([(-NECK_X, -hw), (-2.0, -(HUB_D / 2 + c)), (-2.0, HUB_D / 2 + c), (-NECK_X, hw)]).close()
            .extrude(z1 - z0).val())
    back = box(-2.0, 60, -SCREW_RELIEF_HALF, SCREW_RELIEF_HALF, z0, z1)
    return fuse(hub, arm, neck, back)


def real_horn():
    """The arm itself, for fit checks and renders (servo frame). Thickness from leg.ARM_T; the clamp screw is left out."""
    z0, z1 = L.G_HORN - L.ARM_T, L.G_HORN
    tip_x = -L.ARM_HOLES[1]
    hw = ARM_TIP_W / 2
    neck = (cq.Workplane("XY", origin=(0, 0, z0))
            .polyline([(-NECK_X, -hw), (-2.0, -HUB_D / 2 + 0.3), (-2.0, HUB_D / 2 - 0.3), (-NECK_X, hw)]).close()
            .extrude(z1 - z0).val())
    h = fuse(cyl(HUB_D / 2, (0, 0, z0), (0, 0, z1)), cyl(hw, (tip_x, 0, z0), (tip_x, 0, z1)),
             box(tip_x, -NECK_X + 0.01, -hw, hw, z0, z1), neck)
    return cut(h, cyl(2.5, (0, 0, z0 - 1), (0, 0, z1 + 1)),
               *[cyl(1.25, (-d, 0, z0 - 1), (-d, 0, z1 + 1)) for d in L.ARM_HOLES])


@dataclass
class Variant:
    name: str
    horn_t: float          # horn cheek thickness
    horn_r: float          # cheek radius about the joint axis
    rib_h: float           # arm ribs: height, thickness, clearance to the arm
    rib_t: float
    rib_clear: float
    idler_in: float        # servo z of the idler cheek's inner face
    idler_out: float       # servo z of its outer face (the femur's print bed face)
    idler_r: float
    kind: str              # "bearing" or "journal"
    bore_r: float = 3.1    # journal bore radius (6 mm shoulder bolt)


A = Variant("A_bearing", horn_t=7.0, horn_r=18.0, rib_h=5.5, rib_t=3.0, rib_clear=0.2,
            idler_in=COXA_BOT - 1.0, idler_out=COXA_BOT - 9.0, idler_r=18.0, kind="bearing")
B = Variant("B_journal", horn_t=8.0, horn_r=19.0, rib_h=5.5, rib_t=3.0, rib_clear=0.2,
            idler_in=COXA_BOT - 0.3, idler_out=COXA_BOT - 8.0, idler_r=18.0, kind="journal")

# 625-2RS bearing in variant A
BRG_D, BRG_W, BRG_SEAT = 16.0, 5.0, 16.1   # seat: try 16.1 for a light press on the AD5M; 16.2 if too tight
LIP_ID = 12.0


# ================================================================ coxa
def coxa_pocket():
    """leg.pocket() without the M3 idler pivot, and with the shaft-end nut recesses turned into hex tunnels
    up from the new, lower floor face to the same nut height as before."""
    tools = L.pocket(tab_clear=TAB_EXTRA)[:-2]    # drop the M3 pivot hole and its nut pocket
    # wider across the servo: case and tab sections, same heights as leg.pocket()
    w = L.CASE_W / 2 + L.FIT + W_EXTRA
    x0, x1 = -L.SHAFT_FROM_END - L.FIT, L.CASE_L - L.SHAFT_FROM_END + L.FIT
    tools += [box(x0, x1, -w, w, L.CASE_BOT - L.FIT, L.G_HORN + 20),
              box(L.TAB_CX - L.TAB_L / 2 - L.FIT - TAB_EXTRA, L.TAB_CX + L.TAB_L / 2 + L.FIT + TAB_EXTRA, -w, w,
                  L.TAB_BOT - L.FIT, L.G_HORN + 20)]
    old_bot = -L.G_IDLER
    for sy in (-1, 1):
        px, py = L.TAB_CX - L.TAB_HOLE_DX / 2, sy * L.TAB_HOLE_DY / 2
        tools.append(cyl(L.M3_CLEAR / 2, (px, py, COXA_BOT - 1), (px, py, old_bot)))
        tools.append(hex_prism(L.M3_NUT_AF, COXA_BOT - 1, old_bot + L.BOLT_NUT_RECESS)
                     .moved(cq.Location(cq.Vector(px, py, 0))))
    # M5 axle: blind hole + side-entry nut slot toward the parent end of the housing
    tools.append(cyl(M5_CLEAR / 2, (0, 0, COXA_BOT - 1), (0, 0, M5_BLIND_TOP)))
    tools.append(hex_prism(M5_NUT_AF, *M5_NUT_Z).moved(cq.Location(cq.Vector(), cq.Vector(0, 0, 1), 30)))
    tools.append(box(-M5_NUT_AF / 2, M5_NUT_AF / 2, -40, 0, *M5_NUT_Z))   # out through the side wall
    return tools


def coxa():
    housing = box(L.TAB_CX - L.TAB_L / 2 - L.WALL, L.TAB_CX + L.TAB_L / 2 + L.WALL,
                  -HOUSING_HALF_W, HOUSING_HALF_W, COXA_BOT, L.TAB_TOP)
    c = fuse(box(30, 70, COXA_BOT, 16, -L.G_IDLER - L.GAP - L.CHEEK_T, L.G_HORN + L.CHEEK_T),
             place(housing, PITCH, (L.L1, 0, 0)))
    c = L.try_fillet(c, 3.0, "|Y")
    c = cut(fuse(cut(c, place(L.joint_clearance(26), YAW)), place(L.clevis(70), YAW)), place(L.arm_relief(), YAW))
    return cut(c, *[place(t, PITCH, (L.L1, 0, 0)) for t in coxa_pocket()])


# ================================================================ femur
def clevis(v, reach):
    def cheek(z0, z1, r):
        return fuse(cyl(r, (0, 0, z0), (0, 0, z1)), box(-reach, 0, -r, r, z0, z1))
    # Arm glove: the cheek is filled down to just above the servo case, and the real arm outline (hub, filleted
    # neck, 7 mm arm, round tip) is cut out of that fill with a tight fit, so the arm can't rattle. The hub end is
    # open and wide, so the clamp-screw head clears and the clamp screw stays reachable. The two arm holes are only
    # 4 mm apart, so one M3 head fits (outer hole).
    z0, z1 = L.G_HORN - v.rib_h, L.G_HORN + 0.01
    ribs = [cut(cheek(z0, z1, v.horn_r), arm_outline(v.rib_clear, z0 - 1, z1))]
    horn = fuse(cheek(L.G_HORN, L.G_HORN + v.horn_t, v.horn_r), *ribs)
    idler = cheek(v.idler_out, v.idler_in, v.idler_r)
    top = L.G_HORN + v.horn_t + 1
    holes = [cyl(4.5, (0, 0, L.G_HORN - 1), (0, 0, top))]
    holes += [cyl(L.M3_CLEAR / 2, (-d, 0, L.G_HORN - 1), (-d, 0, top)) for d in L.ARM_HOLES]
    if v.kind == "bearing":
        holes += [cyl(BRG_SEAT / 2, (0, 0, v.idler_in - BRG_W), (0, 0, v.idler_in + 1)),   # bearing, from inside
                  cyl(LIP_ID / 2, (0, 0, v.idler_out - 1), (0, 0, v.idler_in - BRG_W + 0.01))]
    else:
        holes += [cyl(v.bore_r, (0, 0, v.idler_out - 1), (0, 0, v.idler_in + 1))]         # shoulder bolt bore
    return cut(fuse(horn, idler), *holes)


def arm_relief(v):
    """Room for the arm inside the child link (same outline as the glove), so nothing but the glove touches it."""
    return arm_outline(v.rib_clear, L.G_HORN - L.ARM_T - 0.5, L.G_HORN)


def femur(v):
    yc = (-L.G_IDLER + L.TAB_TOP) / 2
    top = L.G_HORN + v.horn_t
    f = fuse(
        box(27, 60, v.idler_out, top, -v.horn_r, v.horn_r),
        # keel: carries the idler cheek's load into the shin and keeps the underside flat for printing
        box(27, L.L2 - 25, v.idler_out, -10, -9, 9),
        L.faceted_segment([(30, 0.75 * L.FEMUR_R, 0), (55, L.FEMUR_R, 12), (L.L2 + 12, L.FEMUR_R, -8),
                           (L.L2 + 22, 0.9 * L.FEMUR_R, 6), (L.L2 + 32, 0.55 * L.FEMUR_R, 20)], yc, seed=10),
    )
    clear = cyl(FEMUR_R_CLEAR, (0, 0, COXA_BOT - 0.01), (0, 0, L.G_HORN))
    clear = fuse(clear, cyl(FEMUR_R_CLEAR, (0, 0, v.idler_in), (0, 0, COXA_BOT + 0.01)))
    f = cut(fuse(cut(f, place(clear, PITCH)), place(clevis(v, 60), PITCH)), place(arm_relief(v), PITCH))
    f = cut(f,
            box(L.L2 - 25, L.L2 + 60, -80, -L.G_IDLER, -40, 40),
            box(-80, L.L2 + 80, -80, v.idler_out, -80, 80),
            *[place(t, PITCH, (L.L2, 0, 0)) for t in L.pocket(-L.KNEE_SHIFT, L.KNEE_TAB_CLEAR)])
    return f


# ================================================================ hardware (for renders only), servo frame
def hardware(v):
    parts = []
    if v.kind == "bearing":
        z1 = v.idler_in
        parts.append(cut(cyl(BRG_D / 2, (0, 0, z1 - BRG_W), (0, 0, z1)), cyl(2.5, (0, 0, z1 - 6), (0, 0, z1 + 1))))
        parts.append(cut(cyl(5.0, (0, 0, COXA_BOT - 1), (0, 0, COXA_BOT)), cyl(2.6, (0, 0, -40), (0, 0, 0))))  # washer
        hw = z1 - BRG_W
        parts.append(cut(cyl(5.0, (0, 0, hw - 1), (0, 0, hw)), cyl(2.6, (0, 0, -60), (0, 0, 0))))           # washer
        parts.append(fuse(cyl(4.75, (0, 0, hw - 1 - 2.75), (0, 0, hw - 1)), cyl(2.5, (0, 0, hw - 1), (0, 0, hw - 1 + 16))))
    else:
        head0 = COXA_BOT - 8.0
        parts.append(fuse(cyl(5.0, (0, 0, head0 - 4.5), (0, 0, head0)), cyl(3.0, (0, 0, head0), (0, 0, COXA_BOT)),
                          cyl(2.5, (0, 0, COXA_BOT), (0, 0, COXA_BOT + 9.5))))
    parts.append(hex_prism(8.0, M5_NUT_Z[0] + 0.15, M5_NUT_Z[1] - 0.15)
                 .moved(cq.Location(cq.Vector(), cq.Vector(0, 0, 1), 30)))
    return parts


def stock():
    parts, _ = L.build()
    return parts["coxa"][1], parts["femur"][1]


def print_pose(shape):
    """Idler side (servo -z = link -y) down on the bed, pockets open upward."""
    s = shape.rotate((0, 0, 0), (1, 0, 0), 90)
    bb = s.BoundingBox()
    return s.translate(cq.Vector(-bb.xmin, -bb.ymin, -bb.zmin))


def volume_cm3(s):
    return s.Volume() / 1000


if __name__ == "__main__":
    out = HERE / "variants"
    for v in (A, B):
        d = out / v.name
        d.mkdir(parents=True, exist_ok=True)
        c, f = coxa(), femur(v)
        for nm, s in (("coxa", c), ("femur", f)):
            assert s.isValid(), (v.name, nm)
            cq.exporters.export(print_pose(s), str(d / f"{nm}.stl"), tolerance=0.02, angularTolerance=0.1)
            cq.exporters.export(s, str(d / f"{nm}.step"))
        print(v.name, f"coxa {volume_cm3(c):.1f} cm3, femur {volume_cm3(f):.1f} cm3")
    sc, sf = stock()
    print("stock", f"coxa {volume_cm3(sc):.1f} cm3, femur {volume_cm3(sf):.1f} cm3")
