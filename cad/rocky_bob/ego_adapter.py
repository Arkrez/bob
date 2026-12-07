"""Printed EGO 56 V adapter, built into the under-belly cradle: no bought dock.

    pip install cadquery
    python ego_adapter.py          -> stl/ego_cradle_dock.stl, stl/ego_fit_coupon.stl (+ step/)

This replaces ego_mount.py's plain plate + third-party dock with ONE printed part. The plate bolts under
Bob's floor; two hooked rails hang from it and catch the grooves along the sides of the pack's top
"tongue"; a pocket in the plate takes the pack's spring latch; a terminal block at the front end holds two
flat metal blades that slide into the pack's + and - slots (the two OUTER slots of its terminal row; the
middle ones are signal and stay empty).

  !!  Every number in the MEASURE block is an estimate. EGO publishes no drawing of the interface and the
  !!  open printed adapters don't give dimensions (people caliper their pack). Measure your pack (see
  !!  docs/EGO_ADAPTER.md for which number is which), edit MEASURE, and print ego_fit_coupon.stl first
  !!  (about 20 g, 1 h): it's the front 60 mm of the real part, rails + terminal block + blade slots.

Contacts: two strips of brass (1/4" x 0.032" hobby strip, or 1 mm sheet), length printed by this script,
each with one 3.4 mm hole. Push a
strip into each blade slot from the back (pack side) until its tab shows in the solder pocket and its hole
lines up, lock it with an M3 x 16 screw
down from the top face (it self-taps into the plastic below the blade), solder the 12 AWG lead
to the tab that sticks into the pocket, heat-shrink it. Each lead lies in its own channel in the TOP face
back to the power bay; the floor closes the channels and the pocket when the plate is bolted up, so the
live metal is enclosed and the leads can't be pulled on the joints.

Coordinates: like ego_mount.py, origin under Bob's frame, +x forward, z = 0 is the floor's underside, the
plate hangs below it. The pack's top face (tongue top) sits against the plate's underside, z = -PLATE_T.
Print plate-down (top face on the bed), PETG, 4 walls, 40 % gyroid; supports only under the rail lips
(or set LIP_SUPPORT_FREE).
"""

import pathlib

import cadquery as cq

HERE = pathlib.Path(__file__).resolve().parent

# ---------------------------------------------------------------- MEASURE (estimates, see the doc)
TONGUE_W = 74.0        # A  width of the pack's raised tongue, across, at the grooves (outside to outside)
GROOVE_DEPTH = 3.5     # B  how far each side groove goes into the tongue
GROOVE_TOP = 4.0       # C  tongue top face down to the groove's upper wall (= the rail lip's top)
GROOVE_H = 4.0         # D  groove height (lip thickness = D - CLR)
TERM_Y = 22.0          # E  pack centreline to the centre of each outer (+ / -) terminal slot
TERM_Z = 9.0           # F  tongue top face down to the centre of the terminal slots
SLOT_H = 8.0           # G  terminal slot height (blade is G - 1 tall)
SLOT_DEPTH = 14.0      # H  how deep a blade can go into its slot, from the pack's front face
LATCH_X = 150.0        # J  pack front face back to the FRONT edge of the latch tooth (pack fully home)
LATCH_W, LATCH_L = 20.0, 10.0   # K  latch tooth width (across) and length (fore-aft), plus room for it
PACK_L = 195.0         # pack length (front face to back face), from EGO_POWER.md

CLR = 0.3              # sliding clearance on each side; 0.2-0.4 for PETG on a tuned printer
LIP_SUPPORT_FREE = False   # True: 45 deg chamfer under each lip (prints without supports, less bearing face)

# ---------------------------------------------------------------- the part
PLATE_W = 104.0        # across. Pack is 148 wide; the strap slots sit just outside the rails
PLATE_T = 8.0          # thick enough for a 5 mm lead channel in the top face
CENTRE_X = -5.0        # pack centred under the COM (rl/ego_eval.py PACK["x"]), as ego_mount.py
FRONT_X = CENTRE_X + PACK_L / 2       # where the pack's front face stops (local block rear face)
RAIL_WALL = 3.5        # rail wall thickness
TB_L = 26.0            # terminal block length (fore-aft), in front of the pack's front face
TB_DROP = 20.0         # terminal block hangs this far below the plate
BLADE_T = 0.81         # brass strip, 1/4" x 0.032" (hobby-store size); 1.0 mm sheet works too
BLADE_H = 6.35         # strip width = blade height. Must be <= SLOT_H - 0.5
BLADE_SLOT_T = BLADE_T + 0.25   # slot it slides in
POCKET = (12.0, 16.0)  # solder pocket per lead: x long, y wide, open to the top face (the floor closes it)
WIRE_CH = (4.8, 5.0)   # lead channel in the top face: width, depth. 12 AWG silicone is ~4.0-4.4 mm OD
WIRE_CH_Y = 14.0       # channels at y = +/-14, clear of the latch pocket
PINCH = 3.6            # channel narrows to this at two points: grips the lead's silicone (strain relief)
WIRE_EXIT_X = -40.0    # channels end here: drill a 14 mm hole in the floor above, into the power bay
M3, M3_PILOT = 3.4, 2.6          # blade lock screw clearance, self-tapping pilot in PETG
M4, M4_CSK = 4.4, 8.6             # floor bolts: M4 x 16 countersunk from below (flush, the pack slides under)
FLOOR_BOLTS = [(x, y) for x in (CENTRE_X - 85.0, CENTRE_X + 62.0) for y in (-26.0, 26.0)]
STRAP_X = CENTRE_X - 55.0         # one 25 mm velcro loop round the pack's back half (backup to the latch)
STRAP_SLOT = (27.0, 5.0)          # x, y
LEAD_IN = 3.0                     # chamfer on the rails' rear ends so the pack finds them


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def blade_strip():
    """(length, height) of the brass strip to cut: into the pack, through the block, 6 mm tab in the pocket."""
    pocket_rear = TB_L - 3.0 - POCKET[0]          # from the block's rear face
    return SLOT_DEPTH - 1.0 + pocket_rear + 6.0, min(BLADE_H, SLOT_H - 0.5)


def lock_x():
    """Lock screw x, from the block's rear face: midway along the blade's buried length."""
    return (TB_L - 3.0 - POCKET[0]) / 2


def rails(x0, x1):
    """Both hooked rails, from x0 (rear) to x1 (front)."""
    z_top = -PLATE_T
    z_lip_top = z_top - GROOVE_TOP + CLR
    z_lip_bot = z_top - GROOVE_TOP - GROOVE_H + CLR
    out = None
    for s in (-1, 1):
        y_in_wall = s * (TONGUE_W / 2 + CLR)                  # wall's inner face
        y_out_wall = s * (TONGUE_W / 2 + CLR + RAIL_WALL)
        y_lip = s * (TONGUE_W / 2 - GROOVE_DEPTH + CLR)       # lip tip
        wall = box(x0, x1, min(y_in_wall, y_out_wall), max(y_in_wall, y_out_wall), z_lip_bot, z_top + 0.01)
        lip = box(x0, x1, min(y_lip, y_in_wall), max(y_lip, y_in_wall), z_lip_bot, z_lip_top)
        r = wall.union(lip)
        if LIP_SUPPORT_FREE:     # printed plate-down the lip's top face is the overhang: chamfer it at 45 deg
            d = GROOVE_DEPTH - CLR
            tri = (cq.Workplane("YZ").polyline([(y_in_wall, z_lip_top), (y_lip, z_lip_top),
                                                (y_in_wall, z_lip_top + abs(y_lip - y_in_wall))]).close()
                   .extrude(x1 - x0).translate((x0, 0, 0)))
            r = r.union(tri) if d > 0 else r
        # lead-in: chamfer the rear end of wall + lip
        r = r.cut(cq.Workplane("XY").box(LEAD_IN * 2, LEAD_IN * 2, 60).rotate((0, 0, 0), (0, 0, 1), 45)
                  .translate((x0, y_lip, z_top - 20)))
        out = r if out is None else out.union(r)
    return out


def terminal_block(with_plate_len=None):
    """Block in front of the pack, blade slots, lock screws, solder pockets. Returns (solid, cuts)."""
    x0, x1 = FRONT_X, FRONT_X + TB_L
    half = TONGUE_W / 2 + CLR + RAIL_WALL
    solid = box(x0, x1, -half, half, -PLATE_T - TB_DROP, -PLATE_T + 0.01)
    cuts = []
    blen, bh = blade_strip()
    zc = -PLATE_T - TERM_Z
    for s in (-1, 1):
        y = s * TERM_Y
        # blade slot: from the block's rear face forward into the solder pocket
        cuts.append(box(x0 - 0.1, x1 - 3.0 - POCKET[0] + 0.5, y - BLADE_SLOT_T / 2, y + BLADE_SLOT_T / 2,
                        zc - bh / 2 - 0.2, zc + bh / 2 + 0.2))
        # solder pocket, open at the top face, down to just below the slot
        px1 = x1 - 3.0
        cuts.append(box(px1 - POCKET[0], px1, y - POCKET[1] / 2, y + POCKET[1] / 2, zc - bh / 2 - 2.0, 0.1))
        # lock pin: M3 x 16 down from the top face through the blade's 3.4 mm hole, self-tapping into a
        # 2.6 mm pilot below the blade. Its head sits in a counterbore, under the floor.
        sx = x0 + lock_x()
        zb = zc - bh / 2                                    # blade's lower edge
        cuts.append(cq.Workplane("XY").workplane(offset=zb).center(sx, y).circle(M3 / 2).extrude(-zb + 0.1))
        cuts.append(cq.Workplane("XY").workplane(offset=-16.5).center(sx, y).circle(M3_PILOT / 2).extrude(16.5 + zb))
        cuts.append(cq.Workplane("XY").workplane(offset=-3.4).center(sx, y).circle(3.3).extrude(3.5))   # head
    # rib between + and -: the middle of the block stays solid (no pocket there); signal slots stay empty
    return solid, cuts


def plate(x0, x1):
    p = box(x0, x1, -PLATE_W / 2, PLATE_W / 2, -PLATE_T, 0.0).edges("|Z").fillet(8.0)
    return p


def channels(x_front, x_back):
    cuts = []
    for s in (-1, 1):
        y = s * WIRE_CH_Y
        # from the solder pocket inward/back: pocket is at y = +/-TERM_Y, channel at +/-WIRE_CH_Y
        px = FRONT_X + TB_L - 3.0 - POCKET[0] / 2
        cuts.append(box(min(px, x_back), px, y - WIRE_CH[0] / 2, y + WIRE_CH[0] / 2, -WIRE_CH[1], 0.1))
        cuts.append(box(px - WIRE_CH[0] / 2, px + WIRE_CH[0] / 2, min(y, s * TERM_Y), max(y, s * TERM_Y),
                        -WIRE_CH[1], 0.1))
    return cuts


def build(x_rear, coupon=False):
    """The part from x_rear to the front of the terminal block."""
    x_front = FRONT_X + TB_L
    body = plate(x_rear, x_front)
    body = body.union(rails(x_rear, FRONT_X))
    tb, cuts = terminal_block()
    body = body.union(tb)
    cuts += channels(x_front, x_rear if coupon else WIRE_EXIT_X)
    if not coupon:
        # latch pocket in the plate's underside (pack's tooth springs up into it)
        lx = FRONT_X - LATCH_X
        cuts.append(box(lx - LATCH_L - 1.0, lx + 1.0, -LATCH_W / 2 - 0.5, LATCH_W / 2 + 0.5,
                        -PLATE_T - 0.1, -PLATE_T + 4.0))
        for x, y in FLOOR_BOLTS:
            cuts.append(cq.Workplane("XY").workplane(offset=-PLATE_T - 1).center(x, y).circle(M4 / 2)
                        .extrude(PLATE_T + 2))
            cuts.append(cq.Solid.makeCone(M4_CSK / 2, 0.0, M4_CSK / 2, cq.Vector(x, y, -PLATE_T - 0.01)))
        for s in (-1, 1):
            y = s * (PLATE_W / 2 - 7.0)
            cuts.append(box(STRAP_X - STRAP_SLOT[0] / 2, STRAP_X + STRAP_SLOT[0] / 2,
                            y - STRAP_SLOT[1] / 2, y + STRAP_SLOT[1] / 2, -PLATE_T - 1, 1))
        # zip-tie bar at the channel exit: a slot across both channels, through the plate
        # lightening pockets in the top face (the floor covers them), 3 mm skin left under the pack
        for y0, y1 in ((19.0, 37.0), (-37.0, -19.0), (-8.0, 8.0)):
            xa = WIRE_EXIT_X - 5.0 if y0 == -8.0 else FLOOR_BOLTS[0][0] + 9.0
            for xs in ((xa, FLOOR_BOLTS[2][0] - 9.0),):
                cuts.append(box(xs[0], xs[1], y0, y1, -PLATE_T + 3.0, 0.1).edges("|Z").fillet(3.0))
    for c in cuts:
        body = body.cut(c if isinstance(c, cq.Workplane) else cq.Workplane("XY").add(c))
    if not coupon:
        for s in (-1, 1):
            for x in (WIRE_EXIT_X + 8.0, WIRE_EXIT_X + 20.0):
                for side in (-1, 1):
                    yb = s * WIRE_CH_Y + side * (PINCH / 2 + (WIRE_CH[0] - PINCH) / 4)
                    body = body.union(box(x, x + 6.0, yb - (WIRE_CH[0] - PINCH) / 4, yb + (WIRE_CH[0] - PINCH) / 4,
                                          -WIRE_CH[1] - 0.05, -0.3))
    return body


def main():
    full = build(FRONT_X - PACK_L + 10.0)        # rails stop 10 mm short of the pack's back (release button)
    coupon = build(FRONT_X - 34.0, coupon=True)  # front 60 mm: rails, block, blade slots, one channel stub
    (HERE / "stl").mkdir(exist_ok=True)
    (HERE / "step").mkdir(exist_ok=True)
    for name, part in (("ego_cradle_dock", full), ("ego_fit_coupon", coupon)):
        cq.exporters.export(part, str(HERE / "stl" / f"{name}.stl"))
        cq.exporters.export(part, str(HERE / "step" / f"{name}.step"))
        bb = part.val().BoundingBox()
        print(f"{name}: {bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.0f} mm, "
              f"~{part.val().Volume() * 1.24e-3 * 0.45 * 1.03:.0f} g PETG (same estimate as ego_mount.py)")
    blen, bh = blade_strip()
    print(f"blade strips: 2 x {blen:.1f} x {bh:.2f} x {BLADE_T} mm brass, 3.4 mm hole "
          f"{lock_x() + SLOT_DEPTH - 1.0:.1f} mm from the blade tip, centred on its height")


if __name__ == "__main__":
    main()
