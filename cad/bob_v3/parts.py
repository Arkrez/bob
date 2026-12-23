"""Bob V3 parts in CadQuery. Each function returns one part in its own frame; assembly.py puts them together.

Limb frame (coxa): yaw axis = z, limb points along +x, pitch axis = the line x = L_COXA, z = 0 (along y).
Stack along the pitch axis, from -y to +y:
    idle plate | gap | coxa plate | RS04 (arms: RS03) | gap | drive plate          (hip end)
    idle plate | gap | knuckle | gap | RS06 (bolted to the drive plate) (knee end)
so both ends of the femur are held on both sides, and the yaw axis runs in two bearings in the two decks.
Bob V1 broke at the hip yaw joint; here no yaw bending load goes through the motor.
"""
from math import cos, pi, sin

import cadquery as cq

import params as P

M = P.PLATE_FEMUR
STACK = M + 2 + P.PLATE_COXA + P.PITCH.depth + 1.5 + M
Y0 = -STACK / 2                                   # outer face of the idle plate
Y_IDLE = (Y0, Y0 + M)
Y_COXA = (Y0 + M + 2, Y0 + M + 2 + P.PLATE_COXA)
Y_PITCH = (Y_COXA[1], Y_COXA[1] + P.PITCH.depth)
Y_DRIVE = (Y_PITCH[1] + 1.5, Y_PITCH[1] + 1.5 + M)
Y_RS06 = (Y_DRIVE[0] - P.KNEE.depth, Y_DRIVE[0])
Y_KNUCKLE = (Y_IDLE[1] + 2, Y_RS06[0] - 1.5)
Y_TUBE = (Y_KNUCKLE[0] + Y_KNUCKLE[1]) / 2
BEARING_BIG = (25, 37, 7)     # 6805: pitch and knee idle side (bore, OD, width)
BEARING_YAW = (20, 32, 7)     # 6804: bottom of the yaw axis
BEARING_TOP = (40, 52, 7)     # 6808: top of the yaw axis, round the RS02's output, so the motor only sees torque
CUP = 8.5 - M                 # how far the idle plate's bearing cups stand out
CLAMP_R = (50, 98)            # the tube clamp, measured from the knee axis
FIT = {3: 3.4, 4: 4.5, 5: 5.5, 6: 6.6}


def xz(y):
    """Workplane in the limb's side view: local x = x, local y = z, extruding towards +y."""
    return cq.Workplane(cq.Plane((0, y, 0), xDir=(1, 0, 0), normal=(0, -1, 0)))


def slab(sketch_fn, y):
    """Extrude a side-view outline from y[0] to y[1]."""
    return sketch_fn(xz(y[1])).extrude(y[1] - y[0])


def cyl(x, z, r, y):
    return slab(lambda w: w.center(x, z).circle(r), y)


def bolts(x, z, bcd, n, screw, y, phase=0.0):
    pts = [(x + bcd / 2 * cos(2 * pi * i / n + phase), z + bcd / 2 * sin(2 * pi * i / n + phase)) for i in range(n)]
    return slab(lambda w: w.pushPoints(pts).circle(FIT[screw] / 2), y)


def link_outline(w, x1, r1, x2, r2):
    """Convex hull of two circles on the x axis (a tapered link)."""
    d = x2 - x1
    b = (r1 - r2) / d
    c, s = b, (1 - b * b) ** 0.5
    return (w.moveTo(x1 + r1 * c, r1 * s).lineTo(x2 + r2 * c, r2 * s)
            .threePointArc((x2 + r2, 0), (x2 + r2 * c, -r2 * s)).lineTo(x1 + r1 * c, -r1 * s)
            .threePointArc((x1 - r1, 0), (x1 + r1 * c, r1 * s)).close())


# ---------------------------------------------------------------- limb
LUG_Z = (P.GAP / 2 - 16, P.GAP / 2 - 6)      # top lug; the bottom one mirrors it


def pitch_motor(arm):
    return P.ARM_PITCH if arm else P.PITCH


def coxa_plate(arm=False):
    """7 mm 6061. The pitch motor's back bolts to it; a stub boss carries the femur's idle-side bearing."""
    a = pitch_motor(arm)
    p = slab(lambda w: w.moveTo(-22, -LUG_Z[1]).lineTo(-22, LUG_Z[1]).lineTo(P.L_COXA - 20, LUG_Z[1])
             .lineTo(P.L_COXA - 20, -LUG_Z[1]).close(), Y_COXA)
    p = p.union(cyl(P.L_COXA, 0, a.od / 2, Y_COXA))
    p = p.union(cyl(P.L_COXA, 0, BEARING_BIG[0] / 2, (Y_IDLE[0], Y_COXA[0])))
    p = p.union(cyl(P.L_COXA, 0, BEARING_BIG[0] / 2 + 3, (Y_COXA[0] - 1, Y_COXA[0])))
    p = p.cut(bolts(P.L_COXA, 0, a.case_bcd, a.case_n, a.case_screw, Y_COXA, pi / 8))
    p = p.cut(cyl(P.L_COXA, 0, 6, (Y_IDLE[0], Y_COXA[1])))         # cables pass through the stub
    p = p.cut(slab(lambda w: w.center(16, 0).rect(34, 44), Y_COXA).edges("|Y").fillet(8))
    return p


def coxa_lug(top=True, arm=False):
    """10 mm 6061. Bolts to the coxa plate's edge; the top one takes the yaw motor's output
    (RS02 on the legs, RS06 on the arms: only the bolt circle differs), the bottom one the yaw shaft."""
    z0, z1 = LUG_Z
    r = 24
    w = cq.Workplane("XY", origin=(0, 0, z0))
    y0 = Y_COXA[1]
    b = w.circle(r).extrude(z1 - z0).union(
        w.moveTo(-22, y0).lineTo(46, y0).lineTo(46, y0 + 10).lineTo(20, 14).lineTo(-22, 14).close().extrude(z1 - z0))
    if top:           # hub up through the deck: carries the 6808 and meets the RS02's output flange
        a = P.ARM_YAW if arm else P.YAW
        b = b.union(cq.Workplane("XY", origin=(0, 0, z1)).circle(BEARING_TOP[0] / 2 + 2).extrude(1)
                    .faces(">Z").workplane().circle(BEARING_TOP[0] / 2).extrude(5 + P.DECK))
        b = b.cut(w.polarArray(a.out_bcd / 2, 0, 360, a.out_n).circle(FIT[a.out_screw] / 2).extrude(30))
        b = b.cut(w.circle(6).extrude(30))
        return b
    b = b.union(cq.Workplane("XY", origin=(0, 0, z1)).circle(BEARING_YAW[0] / 2 + 3).extrude(7)
                .faces(">Z").workplane().circle(BEARING_YAW[0] / 2).extrude(BEARING_YAW[2] + 0.5))
    b = b.cut(cq.Workplane("XY", origin=(0, 0, z0)).circle(4.2).extrude(40))   # M8 bolt runs through the shaft
    return b.mirror("XY")


def coxa(arm=False):
    """The three milled pieces as one body (they are bolted and dowelled together)."""
    return coxa_plate(arm).union(coxa_lug(True, arm)).union(coxa_lug(False))


SPACERS = ((112, 21), (112, -21))


def femur(side, arm=False):
    """4 mm 6061 link plate, hip axis at the origin, knee at (L_FEMUR, 0). side: 'drive' or 'idle'."""
    a = pitch_motor(arm)
    y = Y_DRIVE if side == "drive" else Y_IDLE
    if side == "drive":
        r1, r2 = P.PITCH.out_bcd / 2 + 13, P.KNEE.od / 2
    else:
        r1, r2 = BEARING_BIG[1] / 2 + 9, BEARING_BIG[1] / 2 + 9
    p = slab(lambda w: link_outline(w, 0, r1, P.L_FEMUR, r2), y)
    if side == "drive":
        p = p.cut(bolts(0, 0, a.out_bcd, a.out_n, a.out_screw, y))
        p = p.cut(cyl(0, 0, 8, y))
        p = p.cut(bolts(P.L_FEMUR, 0, P.KNEE.case_bcd, P.KNEE.case_n, P.KNEE.case_screw, y, pi / 8))
        p = p.cut(cyl(P.L_FEMUR, 0, 22, y))
    else:
        for x in (0, P.L_FEMUR):          # bearing cups: raised ring outside, 1.5 mm lip inside
            p = p.union(cyl(x, 0, BEARING_BIG[1] / 2 + 5, (y[0] - CUP, y[1])))
            p = p.cut(cyl(x, 0, BEARING_BIG[1] / 2, (y[0] - CUP, y[1] - 1.5)))
            p = p.cut(cyl(x, 0, BEARING_BIG[1] / 2 - 2.5, (y[0] - CUP, y[1])))
    for x, z in SPACERS:
        p = p.cut(cyl(x, z, FIT[5] / 2, (y[0] - 6, y[1])))
    # lightening window between the spacers
    p = p.cut(slab(lambda w: w.center(112, 0).slot2D(70, 18), y))
    return p


def femur_spacer():
    x, z = SPACERS[0]
    return cyl(x, z, 6, (Y_IDLE[1], Y_DRIVE[0])).cut(cyl(x, z, 2.75, (Y_IDLE[1], Y_DRIVE[0])))


def knuckle():
    """Tibia knuckle, 6061. Knee axis at the origin, tibia along +x. Split clamp on the 30 mm tube, two M5."""
    a = P.KNEE
    r = 28
    p = cyl(0, 0, r, Y_KNUCKLE)
    p = p.union(slab(lambda w: w.moveTo(0, -r).lineTo(CLAMP_R[0] + 6, -23).lineTo(CLAMP_R[0] + 6, 23).lineTo(0, r).close(), Y_KNUCKLE))
    c = (cq.Workplane("YZ", origin=(CLAMP_R[0], Y_TUBE, 0)).rect(40, 46).extrude(CLAMP_R[1] - CLAMP_R[0]).edges("|X").fillet(6))
    p = p.union(c)
    p = p.cut(cq.Workplane("YZ", origin=(CLAMP_R[0] + 6, Y_TUBE, 0)).circle(P.TUBE_OD / 2 + 0.05).extrude(80))
    p = p.cut(cq.Workplane("XY", origin=(CLAMP_R[0] + 30, Y_TUBE, 20)).rect(50, 2).extrude(20, both=True).translate((2, 0, 0)))
    for x in (CLAMP_R[0] + 14, CLAMP_R[1] - 8):
        p = p.cut(cyl(x, 19, FIT[5] / 2, (Y_TUBE - 30, Y_TUBE + 30)))
    p = p.union(cyl(0, 0, BEARING_BIG[0] / 2, (Y_IDLE[0], Y_KNUCKLE[0])))
    p = p.union(cyl(0, 0, BEARING_BIG[0] / 2 + 3, (Y_KNUCKLE[0] - 1, Y_KNUCKLE[0])))
    p = p.cut(bolts(0, 0, a.out_bcd, a.out_n, a.out_screw, Y_KNUCKLE))
    p = p.cut(cyl(0, 0, 6, (Y_IDLE[0], Y_KNUCKLE[1])))
    return p


def tube(length):
    """30 x 2 mm 6061 tube from the clamp to `length` from the knee axis."""
    x0 = CLAMP_R[0] + 6
    return (cq.Workplane("YZ", origin=(x0, Y_TUBE, 0)).circle(P.TUBE_OD / 2).circle(P.TUBE_OD / 2 - P.TUBE_T).extrude(length - x0))


def foot():
    """Printed TPU ball on a PETG-CF plug, cross-bolted through the tube (M5 and a nut, nothing threads into plastic)."""
    x = P.L_TIBIA
    b = cq.Workplane("XY", origin=(x, Y_TUBE, 0)).sphere(P.FOOT_R)
    s = cq.Workplane("YZ", origin=(x - 52, Y_TUBE, 0)).circle(19.5).extrude(52)
    b = b.union(s).cut(cq.Workplane("YZ", origin=(x - 60, Y_TUBE, 0)).circle(P.TUBE_OD / 2 + 0.2).extrude(48))
    b = b.union(cq.Workplane("YZ", origin=(x - 45, Y_TUBE, 0)).circle(P.TUBE_OD / 2 - P.TUBE_T - 0.2).extrude(40))
    return b.cut(cyl(x - 30, 0, FIT[5] / 2, (Y_TUBE - 30, Y_TUBE + 30)))


# ---------------------------------------------------------------- claw (frame: forearm along +x, knee axis at the origin)
# An arm is a leg with this claw clamped on the tube instead of a foot. The claw closes sideways (along y) on a ball
# that is clamped to the tool shaft. The shaft can tilt in the cup; a pin in one of the ball's grooves stops it rolling.
BALL_R = 32.0
CLAW_X = P.L_FORE - 104          # end of the forearm tube
PIVOT = (CLAW_X + 26, 27)        # moving jaw's M8 pin (x, y from the tube axis)
JAW_T = 34.0                     # jaw thickness (z)


def _ball(x, r):
    return cq.Workplane("XY", origin=(x, Y_TUBE, 0)).sphere(r)


def _pincer(s):
    """Crab pincer outline in the x-y plane, s = +1 / -1 for the +y / -y jaw."""
    cx, y0 = P.L_FORE, Y_TUBE
    return (cq.Workplane("XY", origin=(0, 0, -JAW_T / 2)).moveTo(CLAW_X + 12, y0 + 14 * s).lineTo(CLAW_X + 12, y0 + 40 * s)
            .threePointArc((cx + 2, y0 + 54 * s), (cx + 58, y0 + 12 * s)).lineTo(cx + 46, y0 + 10 * s)
            .lineTo(cx, y0 + 2 * s).lineTo(CLAW_X + 52, y0 + 6 * s).close().extrude(JAW_T))


def claw_block():
    """6061. Split clamp on the tube, a clevis for the moving jaw's pin and a face for the fixed jaw."""
    p = cq.Workplane("YZ", origin=(CLAW_X - 34, Y_TUBE, 0)).rect(40, 40).extrude(34).edges("|X").fillet(6)
    p = p.union(cq.Workplane("XY").box(12, 84, 46).translate((CLAW_X + 6, Y_TUBE, 0)))
    for z in (JAW_T / 2 + 0.5, -JAW_T / 2 - 6.5):
        ear = (cq.Workplane("XY", origin=(0, 0, z)).moveTo(CLAW_X + 6, Y_TUBE - 42).lineTo(CLAW_X + 40, Y_TUBE - 42)
               .lineTo(CLAW_X + 40, Y_TUBE - 16).lineTo(CLAW_X + 12, Y_TUBE).lineTo(CLAW_X + 40, Y_TUBE + 16)
               .lineTo(CLAW_X + 40, Y_TUBE + 42).lineTo(CLAW_X + 6, Y_TUBE + 42).close().extrude(6))
        p = p.union(ear)
    p = p.cut(cq.Workplane("YZ", origin=(CLAW_X - 40, Y_TUBE, 0)).circle(P.TUBE_OD / 2 + 0.05).extrude(40))
    p = p.cut(cq.Workplane("XY").box(30, 40, 2).translate((CLAW_X - 20, Y_TUBE + 30, 0)))
    for s in (1, -1):
        p = p.cut(cq.Workplane("XY", origin=(PIVOT[0], Y_TUBE + s * PIVOT[1], -40)).circle(4.05).extrude(80))
    p = p.cut(cq.Workplane("XY", origin=(CLAW_X - 18, Y_TUBE + 0, -40)).pushPoints([(0, 17.6)]).circle(1.7).extrude(80))
    return p


def claw_jaw(moving=True):
    """Printed PETG-CF pincer with a spherical cup. The fixed one takes a second pin; the moving one a toggle link."""
    s = 1 if moving else -1
    p = _pincer(s).cut(_ball(P.L_FORE, BALL_R + 0.4))
    # let the shaft tilt 50 deg either way inside the cup
    p = p.cut(cq.Workplane("XZ", origin=(P.L_FORE, Y_TUBE + s * 0, 0)).circle(17).extrude(40, both=True)
              .intersect(cq.Workplane("XY").box(80, 34, 80).translate((P.L_FORE, Y_TUBE, 0))))
    p = p.cut(cq.Workplane("XY", origin=(PIVOT[0], Y_TUBE + s * PIVOT[1], -40)).circle(4.1).extrude(80))
    p = p.cut(cq.Workplane("XZ", origin=(P.L_FORE, Y_TUBE + 60, 0)).circle(3.1).extrude(120)
              .intersect(cq.Workplane("XY").box(60, 60, 60).translate((P.L_FORE, Y_TUBE + s * 45, 0))))    # roll pin
    return p


def tool_ball(bore=26.0):
    """Printed split ball, two per tool, clamped round the shaft. Eight grooves let the claw hold the tool at 45 deg steps."""
    b = cq.Workplane("XY").sphere(BALL_R).cut(cq.Workplane("XY").circle(bore / 2).extrude(100, both=True))
    for i in range(4):
        g = (cq.Workplane("XZ").moveTo(BALL_R - 4, -26).lineTo(BALL_R + 2, -26).lineTo(BALL_R + 2, 26).lineTo(BALL_R - 4, 26).close()
             .extrude(3.2, both=True))
        b = b.cut(g.rotate((0, 0, 0), (0, 0, 1), 45 * i)).cut(g.rotate((0, 0, 0), (0, 0, 1), 45 * i + 180))
    for z in (16, -16):
        b = b.cut(cq.Workplane("XZ", origin=(0, 0, z)).pushPoints([(19.5, 0), (-19.5, 0)]).circle(1.7).extrude(80, both=True))
    return b.cut(cq.Workplane("XY").box(100, 1, 100))


# ---------------------------------------------------------------- chassis
RAIL_Y, RAIL = 88.0, (20, 40)
X_REAR, X_FRONT, X_SPLIT = -262.0, 338.0, 38.0
HUB_R = {"top": P.YAW.od / 2 + 4, "bottom": 27.0}
POSTS = ((75, 150), (-115, 150), (225, 60), (-245, 60))


def deck(level="top", half="front"):
    """One left-hand deck quarter, 4 mm 6061 (the right-hand one is the same plate flipped over)."""
    x0, x1 = (X_SPLIT, X_FRONT) if half == "front" else (X_REAR, X_SPLIT)
    r = HUB_R[level]
    roots = [(x, y) for x, y, _ in P.LEGS.values()] + [P.ARM[:2]]
    roots = [q for q in roots if x0 < q[0] < x1]
    w = cq.Workplane("XY")
    if half == "front":
        pts = [(x0, 0), (x1 - 12, 0), (x1 - 12, P.ARM[1] - 10), (P.ARM[0] - 10, P.ARM[1] + r * .9), (P.LEGS["F"][0] + r * .5, 150),
               (P.LEGS["F"][0] - r * .5, 170), (90, 150), (x0, 158)]
    else:
        pts = [(x0, 0), (x0, 95), (P.LEGS["R"][0] - 20, 160), (P.LEGS["R"][0] + 30, 165), (-110, 150), (-60, 180), (0, 185), (x1, 158), (x1, 0)]
    d = w.polyline(pts).close().extrude(P.DECK)
    for x, y in roots:
        big = 5 if level == "top" and (x, y) == P.ARM[:2] else 0          # the arms' yaw motor is wider
        d = d.union(w.center(x, y).circle(r + big).extrude(P.DECK))
    d = d.intersect(cq.Workplane("XY").box(x1 - x0, 260, 60, centered=(False, False, True)).translate((x0, 0, 0)))
    for x, y in roots:
        if level == "top":
            d = d.union(cq.Workplane("XY", origin=(x, y, P.DECK - 8.5)).circle(31).extrude(8.5))      # 6808 seat, 1.5 mm lip on top
            d = d.cut(cq.Workplane("XY", origin=(x, y, P.DECK - 8.5)).circle(26).extrude(7)).cut(w.center(x, y).circle(24).extrude(P.DECK))
            a = P.ARM_YAW if (x, y) == P.ARM[:2] else P.YAW
            d = d.cut(w.center(x, y).polarArray(a.case_bcd / 2, 30, 360, a.case_n).circle(FIT[a.case_screw] / 2).extrude(P.DECK))
        else:      # 6804 seat: a raised ring milled on the underside, 1.5 mm lip on top
            d = d.union(cq.Workplane("XY", origin=(x, y, P.DECK - 8.5)).circle(22).extrude(8.5))
            d = d.cut(cq.Workplane("XY", origin=(x, y, P.DECK - 8.5)).circle(16).extrude(7)).cut(w.center(x, y).circle(14).extrude(P.DECK))
    for i in range(8):
        xh = X_REAR + 30 + i * 76
        if x0 + 8 < xh < x1 - 30:
            d = d.cut(w.center(xh, RAIL_Y).circle(FIT[5] / 2).extrude(P.DECK))
    for x, y in POSTS:
        if x0 < x < x1:
            d = d.cut(w.center(x, y).circle(FIT[6] / 2).extrude(P.DECK))
    win = [(100, 38, 90, 50), (215, 30, 70, 32)] if half == "front" else [(-40, 38, 90, 50), (-160, 38, 90, 50)]
    for x, y, a, b in win:
        d = d.cut(w.center(x, y).rect(a, b).extrude(P.DECK).edges("|Z").fillet(8))
    return d


def rail():
    """20 x 40 T-slot rail, 580 mm (drawn as a box tube with the same mass per metre, about 0.80 kg/m)."""
    return (cq.Workplane("YZ", origin=(X_REAR + 4, 0, 0)).rect(*RAIL).extrude(580)
            .cut(cq.Workplane("YZ", origin=(X_REAR + 4, 0, 0)).rect(14.6, 34.6).extrude(580)))


def post():
    return cq.Workplane("XY").circle(8).extrude(P.GAP).cut(cq.Workplane("XY").circle(3.3).extrude(P.GAP))


def splice():
    """8 mm 6061 bar that joins the front and rear deck quarters across the split."""
    return cq.Workplane("XY").box(90, 60, 8)


def carapace():
    """Printed crab shell over the top deck, 2.4 mm wall. Printed in six panels that bolt to the deck."""
    def dome(k, h):
        return (cq.Workplane("XY").ellipse(300 * k, 215 * k).workplane(offset=h * .55).ellipse(262 * k, 180 * k)
                .workplane(offset=h * .45).ellipse(150 * k, 92 * k).loft(ruled=False).translate((20, 0, 0)))
    s = dome(1.0, 78).cut(dome(0.984, 75.6).translate((0, 0, -0.01)))
    for x, y in [(x, y) for x, y, _ in P.LEGS.values()] + [P.ARM[:2]]:
        for q in (y, -y):
            a = P.ARM_YAW if (x, y) == P.ARM[:2] else P.YAW
            s = s.cut(cq.Workplane("XY").center(x, q).circle(a.od / 2 + 3).extrude(a.depth + 6))
    return s


def eye():
    """Eye stalk: the camera sits in the ball."""
    s = cq.Workplane("XY").circle(9).extrude(56).union(cq.Workplane("XY", origin=(0, 0, 66)).sphere(20))
    return s.cut(cq.Workplane("YZ", origin=(12, 0, 66)).circle(9).extrude(20))


def motor(a):
    """Stand-in for an actuator: housing z 0..depth, output flange on top."""
    m = cq.Workplane("XY").circle(a.od / 2).extrude(a.depth - 3).edges(">Z").chamfer(2)
    return m.union(cq.Workplane("XY", origin=(0, 0, a.depth - 3)).circle(a.out_bcd / 2 + 6).extrude(3))
