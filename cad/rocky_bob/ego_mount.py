"""EGO 56 V pack cradle: bolts under Rocky-Bob's flat floor so the pack slides out the back for charging.

    pip install cadquery
    python ego_mount.py            -> stl/ego_cradle.stl, step/ego_cradle.step

How it goes together (see docs/EGO_POWER.md, "Onboard mount"):
  Bob's floor  <- 4 x M4 bolts through the floor (drill the floor using the cradle as the template) ->
  cradle plate <- the third-party EGO 56 V adapter/dock (power-wheels style), screwed up into the slots ->
  EGO pack, slid in from the BACK until the dock's latch clicks; a 25 mm velcro strap through the strap
  slots wraps around the pack as a backup.
To charge: press the pack's release button, slide it back out between the rear legs (32 mm clear each
side of the pack at the hip pods), drop it in the EGO charger.

The adapter's own screw holes differ between sellers, so its screws go through slots: the cross slots
take any hole pattern 20-90 mm wide on two rows 40-90 mm apart. Measure yours and check before printing.
Print flat (top face down), PETG, 4 walls, 40 % gyroid: about 75 g.

To skip the bought dock, ego_adapter.py prints the EGO rails, latch pocket and terminals into the cradle
(docs/EGO_ADAPTER.md).
"""

import pathlib

import cadquery as cq

HERE = pathlib.Path(__file__).resolve().parent

PLATE = (200.0, 112.0, 6.0)       # x (fore-aft), y, z  mm. Shorter than the 195 mm pack + latch overhang
CENTRE_X = -5.0                   # on Bob's frame: the pack sits centred under the COM (rl/ego_eval.py PACK["x"])
FLOOR_BOLTS = [(x, y) for x in (-82.0, 82.0) for y in (-44.0, 44.0)]   # M4 through Bob's floor
M4 = 4.4
ADAPTER_ROWS = (-45.0, -20.0, 20.0, 45.0)   # x of the cross slots for the adapter's screws
ADAPTER_SLOT = (70.0, M4)                   # slot length across (y), width
STRAP_SLOTS_X = (-62.0, 62.0)               # 25 mm velcro strap, one loop near each end of the pack
STRAP_SLOT = (5.0, 27.0)                    # x, y
STOP_LIP = (6.0, 80.0, 18.0)                # front end: x thick, y wide, hangs z below the plate (pack can't
                                            # slide forward past the dock and into the ToF window)


def cradle():
    px, py, pz = PLATE
    plate = cq.Workplane("XY").box(px, py, pz, centered=(True, True, False)).translate((0, 0, -pz))
    plate = plate.edges("|Z").fillet(8.0)
    lip = (cq.Workplane("XY").box(*STOP_LIP, centered=(False, True, False))
           .translate((px / 2 - STOP_LIP[0], 0, -pz - STOP_LIP[2])))
    body = plate.union(lip)
    # holes, all straight through in z
    cut = cq.Workplane("XY").workplane(offset=-pz - STOP_LIP[2] - 1)
    for x, y in FLOOR_BOLTS:
        body = body.cut(cut.center(x, y).circle(M4 / 2).extrude(50))
        body = body.cut(cq.Workplane("XY").workplane(offset=-pz - 1).center(x, y).circle(4.2).extrude(3.5))   # washer seat
    for x in ADAPTER_ROWS:
        body = body.cut(cut.center(x, 0).slot2D(ADAPTER_SLOT[0], ADAPTER_SLOT[1], angle=90).extrude(50))
    for x in STRAP_SLOTS_X:
        for y in (-(py / 2 - 8), py / 2 - 8):
            body = body.cut(cut.center(x, y).rect(*STRAP_SLOT).extrude(50).edges("|Z").fillet(1.5))
    return body.translate((CENTRE_X, 0, 0))


def main():
    c = cradle()
    (HERE / "stl").mkdir(exist_ok=True)
    (HERE / "step").mkdir(exist_ok=True)
    cq.exporters.export(c, str(HERE / "stl" / "ego_cradle.stl"))
    cq.exporters.export(c, str(HERE / "step" / "ego_cradle.step"))
    vol = c.val().Volume()
    print(f"ego_cradle: {vol / 1000:.0f} cm^3, ~{vol * 1240e-9 * 0.45 * 1000:.0f} g at 45 % fill "
          f"(PLA density; PETG ~3 % heavier)")


if __name__ == "__main__":
    main()
