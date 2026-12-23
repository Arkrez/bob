"""Export Bob V3: STEP + STL for every part, one visual mesh per moving body, and mass properties for the simulation.

    python build.py
Writes step/, stl/ (parts to make), sim_mesh/ (one mesh per body, metres) and mass.json.
"""
import json
import pathlib
from math import radians

import cadquery as cq
import numpy as np
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

import params as P
import parts as K

HERE = pathlib.Path(__file__).resolve().parent
AL, PETG, TPU, STEEL = 2.70e-6, 1.27e-6, 1.21e-6, 7.85e-6      # kg/mm^3
INFILL = 0.55       # printed parts: walls + 40 % gyroid, as a share of solid


def props(shape, rho):
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.val().wrapped, g)
    c = g.CentreOfMass()
    m = g.MatrixOfInertia()
    return g.Mass() * rho, np.array([c.X(), c.Y(), c.Z()]), np.array([[m.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)]) * rho


def cylinder_y(x, z, a, y):
    """Actuator with its axis along y, housing from y[0] to y[1]."""
    return K.cyl(x, z, a.od / 2, y), a.mass / (np.pi * (a.od / 2) ** 2 * (y[1] - y[0]))


def box(mass, size, at):
    s = cq.Workplane("XY").box(*size).translate(at)
    return s, mass / np.prod(size)


def limb_bodies():
    """name -> [(shape, density, colour)] in that body's own frame."""
    motor_c, metal, plastic, tyre = "motor", "metal", "shell", "rubber"
    def coxa(arm):
        return [(K.coxa(arm), AL, metal), (*cylinder_y(P.L_COXA, 0, K.pitch_motor(arm), K.Y_PITCH), motor_c),
                (*box(0.06, (20, 20, 90), (0, 0, 0)), None)]                 # yaw shaft bolt, bearing, screws

    def femur(arm):
        return [(K.femur("drive", arm), AL, metal), (K.femur("idle"), AL, metal), (K.femur_spacer(), AL, metal),
                (K.femur_spacer().translate((0, 0, -2 * K.SPACERS[0][1])), AL, metal),
                (*cylinder_y(P.L_FEMUR, 0, P.KNEE, K.Y_RS06), motor_c), (*box(0.09, (200, 60, 20), (110, 0, 0)), None)]
    tibia = [(K.knuckle(), AL, metal), (K.tube(P.L_TIBIA - 12), AL, metal), (K.foot(), TPU * 0.7, tyre)]
    fore = [(K.knuckle(), AL, metal), (K.tube(K.CLAW_X), AL, metal), (K.claw_block(), AL, metal),
            (K.claw_jaw(True), PETG * 0.8, plastic), (K.claw_jaw(False), PETG * 0.8, plastic),
            (*box(0.12, (45, 24, 40), (K.CLAW_X - 40, K.Y_TUBE - 32, 0)), "motor")]     # HD2522MG closer + toggle
    return {"coxa": coxa(False), "femur": femur(False), "tibia": tibia, "arm_coxa": coxa(True), "arm_femur": femur(True), "fore": fore}


def base_body():
    g = P.GAP / 2
    out = []
    for s in (1, -1):
        for half in ("front", "rear"):
            for level, z in (("top", g), ("bottom", -g - P.DECK)):
                d = K.deck(level, half).translate((0, 0, z))
                out.append((d if s == 1 else d.mirror("XZ"), AL, "metal"))
        for z in (g - 20, -g + 20):
            out.append((K.rail().translate((0, s * K.RAIL_Y, z)), AL, "rail"))
        for x, y in K.POSTS:
            out.append((K.post().translate((x, s * y, -g)), AL, "rail"))
    for z in (g - 4, -g + 4):
        for x in (P.LEGS["M"][0] + 58,):
            for s in (1, -1):
                out.append((K.splice().translate((x, s * 42, z)), AL, "metal"))
    roots = [(x, y) for x, y, _ in P.LEGS.values()] + [P.ARM[:2]]
    for x, y in roots:
        a = P.ARM_YAW if (x, y) == P.ARM[:2] else P.YAW
        for s in (1, -1):
            c = cq.Workplane("XY", origin=(x, s * y, g + P.DECK)).circle(a.od / 2).extrude(a.depth)
            out.append((c, a.mass / (np.pi * (a.od / 2) ** 2 * a.depth), "motor"))
    out.append((K.carapace().translate((0, 0, g + P.DECK)), PETG * 0.9, "shell"))
    for s in (1, -1):
        out.append((K.eye().translate((225, s * 88, g + P.DECK + 28)), PETG * INFILL, "eye"))
    # EGO pack (7.5 Ah, 2.90 kg) between the rails at the back, sliding out rearwards; dock and electronics in front of it
    out.append((*box(2.90, (195, 148, 82), (-185, 0, -4)), "battery"))
    out.append((*box(0.35, (40, 148, 82), (-65, 0, -4)), "black"))       # dock, contactor, fuse
    out.append((*box(1.10, (170, 140, 60), (60, 0, -10)), "black"))      # Pi 5, IMU, CAN, bleeder, converters, fans
    out.append((*box(0.90, (500, 200, 90), (20, 0, 0)), None))           # wiring, screws, e-stop
    return out


def mass_of(items):
    M, C, I = 0.0, np.zeros(3), np.zeros((3, 3))
    parts = [props(s, r) for s, r, _ in items]
    M = sum(m for m, _, _ in parts)
    C = sum(m * c for m, c, _ in parts) / M
    for m, c, i in parts:
        d = c - C
        I += i + m * (d @ d * np.eye(3) - np.outer(d, d))
    return dict(mass=M, com=(C / 1000).tolist(), inertia=(I / 1e6).tolist())


def main():
    for d in ("step", "stl", "sim_mesh"):
        (HERE / d).mkdir(exist_ok=True)
    made = {"coxa_plate": K.coxa_plate(), "coxa_plate_arm": K.coxa_plate(True), "coxa_lug_top": K.coxa_lug(True), "coxa_lug_top_arm": K.coxa_lug(True, arm=True), "coxa_lug_bottom": K.coxa_lug(False),
            "femur_drive": K.femur("drive"), "femur_drive_arm": K.femur("drive", True), "femur_idle": K.femur("idle"), "knuckle": K.knuckle(), "claw_block": K.claw_block(),
            "deck_top_front": K.deck("top", "front"), "deck_top_rear": K.deck("top", "rear"),
            "deck_bottom_front": K.deck("bottom", "front"), "deck_bottom_rear": K.deck("bottom", "rear"), "splice": K.splice(),
            "foot": K.foot(), "claw_jaw_moving": K.claw_jaw(True), "claw_jaw_fixed": K.claw_jaw(False), "tool_ball": K.tool_ball(),
            "carapace": K.carapace(), "eye": K.eye()}
    rep = {}
    for n, s in made.items():
        cq.exporters.export(s, str(HERE / "step" / f"{n}.step"))
        cq.exporters.export(s, str(HERE / "stl" / f"{n}.stl"), tolerance=0.1, angularTolerance=0.2)
        b = s.val().BoundingBox()
        rep[n] = dict(size=[round(v, 1) for v in (b.xlen, b.ylen, b.zlen)], volume_mm3=round(s.val().Volume()), valid=s.val().isValid())
    bodies = {"base": base_body(), **limb_bodies()}
    out = {"parts": rep, "bodies": {}}
    asm = cq.Assembly()
    for n, items in bodies.items():
        out["bodies"][n] = mass_of(items)
        cols = {}
        for s, _, c in items:
            if c:
                cols.setdefault(c, []).append(s)
        out["bodies"][n]["meshes"] = []
        for c, ss in cols.items():
            f = f"{n}_{c}.stl"
            comp = cq.Compound.makeCompound([v for s in ss for v in s.vals()])
            comp.scale(0.001).exportStl(str(HERE / "sim_mesh" / f), 0.0004, 0.5)
            out["bodies"][n]["meshes"].append([f, c])
    b = {n: v["mass"] for n, v in out["bodies"].items()}
    leg, arm = b["coxa"] + b["femur"] + b["tibia"], b["arm_coxa"] + b["arm_femur"] + b["fore"]
    out["leg"], out["arm"], out["total"] = leg, arm, b["base"] + 6 * leg + 2 * arm
    (HERE / "mass.json").write_text(json.dumps(out, indent=1))
    print({k: round(v, 3) for k, v in b.items()}, f"leg {leg:.2f} arm {arm:.2f} total {out['total']:.1f} kg")
    # whole robot, standing
    up = P.FEMUR_UP
    roots = [(x, s * y, s * a, "tibia") for x, y, a in P.LEGS.values() for s in (1, -1)] + [(P.ARM[0], s * P.ARM[1], 0, "fore") for s in (1, -1)]
    for s, _, c in bodies["base"]:
        if c:
            asm.add(s)
    for x, y, az, end in roots:
        L0 = cq.Location(cq.Vector(x, y, 0), cq.Vector(0, 0, 1), az)
        p, k = (up, -90 - up) if end == "tibia" else (20, 60)
        L1 = L0 * cq.Location(cq.Vector(P.L_COXA, 0, 0), cq.Vector(0, -1, 0), p)
        L2 = L1 * cq.Location(cq.Vector(P.L_FEMUR, 0, 0), cq.Vector(0, -1, 0), k)
        pre = "arm_" if end == "fore" else ""
        for n, L in ((pre + "coxa", L0), (pre + "femur", L1), (end, L2)):
            for s, _, c in bodies[n]:
                if c:
                    asm.add(s, loc=L)
    asm.export(str(HERE / "step" / "bob_v3_standing.step"))


if __name__ == "__main__":
    main()
