"""MuJoCo model of Bob V3, built from the CAD's own numbers (cad/bob_v3: params.py, mass.json, sim_mesh/).

    python model.py             # writes bob_v3.xml (no tool) and checks every tool variant loads

build(tool) gives the robot holding one EGO tool. The left claw holds the rear ball (two passive hinges: the pin in the
ball's groove stops the shaft rolling), the right claw the front ball (a point constraint).
"""
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
CAD = HERE.parents[1] / "cad" / "bob_v3"
sys.path.insert(0, str(CAD))
import params as P   # noqa: E402

LIMBS = ["FL", "FR", "ML", "MR", "RL", "RR", "AL", "AR"]        # joint order: 3 joints each, yaw pitch knee
TOOLS = ["none", "trimmer", "blower", "hedge", "polesaw", "mower"]
Y_TUBE = -(P.PLATE_FEMUR + 2 + P.PLATE_COXA + P.PITCH.depth + 1.5 + P.PLATE_FEMUR) / 2 + P.PLATE_FEMUR + 2
_y1 = (P.PLATE_FEMUR + 2 + P.PLATE_COXA + P.PITCH.depth + 1.5 + P.PLATE_FEMUR) / 2 - P.PLATE_FEMUR - P.KNEE.depth - 1.5
Y_TUBE = (Y_TUBE + _y1) / 2 / 1000
LC, LF, LT, LA = P.L_COXA / 1000, P.L_FEMUR / 1000, P.L_TIBIA / 1000, P.L_FORE / 1000
FOOT_R = P.FOOT_R / 1000
STAND_H, STAND_R = P.STAND_H / 1000, P.STAND_R / 1000
ROOT = np.array([[x / 1000, s * y / 1000, 0] for x, y, _ in list(P.LEGS.values()) + [P.ARM] for s in (1, -1)])
AZ = np.array([s * np.radians(a) for *_, a in list(P.LEGS.values()) + [P.ARM] for s in (1, -1)])
JLO = np.array([-0.9, -0.8, -2.9])
JHI = np.array([0.9, 1.75, -0.25])
JLO_ARM = np.array([-0.9, -0.9, -2.7])
JHI_ARM = np.array([0.9, 2.2, 2.7])
# position gains the motors run onboard (N·m/rad, N·m·s/rad), per joint in actuator order (24): legs, then arms
KP = np.array([250.0, 1000.0, 500.0] * 6 + [600.0, 1000.0, 700.0] * 2)
KV = np.array([8.0, 30.0, 14.0] * 6 + [14.0, 26.0, 16.0] * 2)
MOTORS = [(P.ARM_YAW, P.ARM_PITCH, P.KNEE) if n[0] == "A" else (P.YAW, P.PITCH, P.KNEE) for n in LIMBS]
PEAK = np.array([a.peak for m in MOTORS for a in m], float)            # per joint, in actuator order (24)
RATED = np.array([a.rated for m in MOTORS for a in m], float)
RGBA = {"metal": ".72 .74 .77 1", "motor": ".13 .13 .15 1", "rail": ".55 .57 .6 1", "shell": ".86 .30 .16 1", "eye": ".95 .95 .92 1",
        "battery": ".35 .72 .22 1", "black": ".08 .08 .09 1", "rubber": ".1 .1 .1 1"}
MOWER_GRIP = np.array([[-0.62, 0.20, 0.42], [-0.62, -0.20, 0.42]])     # on the handle's side tubes, from the deck centre at axle height
WHEEL_R = 0.10


def _inertial(b):
    I = np.array(b["inertia"])
    return (f'<inertial pos="{" ".join(f"{v:.5f}" for v in b["com"])}" mass="{b["mass"]:.4f}" fullinertia="'
            + " ".join(f"{v:.6f}" for v in (I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2])) + '"/>')


def tool_xml(name, visual):
    """The held tool as a child of the left forearm. Its frame: origin at the rear ball, x along the shaft to the working end."""
    t = P.TOOLS[name]
    g0, L, M = t["grips"][0], t["length"], t["mass"]
    shaft, a, b = 0.20 * M, 0.10, L - 0.10
    rest = M - shaft
    mb = (M * t["com"] - shaft * L / 2 - rest * a) / (b - a)          # lumps at pack and head that put the balance point at com
    ma = rest - mb
    f = 'contype="0" conaffinity="0" group="1"'
    grey, green = 'rgba=".2 .21 .23 1"', 'rgba=".35 .72 .22 1"'
    s = (f'<body name="tool" pos="{LA} {Y_TUBE:.5f} 0" quat="0.70710678 0 -0.70710678 0">'
         '<joint name="ball_pin" type="hinge" axis="0 1 0" damping="0.3" frictionloss="0.2" armature="0.001"/>'
         '<joint name="ball_groove" type="hinge" axis="0 0 1" damping="0.3" frictionloss="0.2" armature="0.001"/>'
         f'<geom name="tool_shaft" type="capsule" fromto="{-g0} 0 0 {L - g0} 0 0" size="0.014" mass="{shaft:.4f}" {f} {grey}/>'
         f'<geom name="tool_pack" type="box" pos="{a - g0} 0 0" size="0.095 0.04 0.06" mass="{ma:.4f}" {f} {green}/>'
         f'<geom name="tool_motor" type="cylinder" pos="{b - g0} 0 0" size="0.045 0.05" mass="{mb:.4f}" {f} {grey}/>'
         f'<geom type="sphere" size="0.032" mass="0.001" rgba=".9 .55 .1 1" {f}/>'
         f'<geom type="sphere" pos="{t["grips"][1] - g0} 0 0" size="0.032" mass="0.001" rgba=".9 .55 .1 1" {f}/>'
         f'<site name="front_ball" pos="{t["grips"][1] - g0} 0 0" size="0.005"/><site name="head" pos="{L - g0} 0 0" size="0.01"/>')
    if visual:
        x = L - g0
        s += {"trimmer": f'<geom type="cylinder" pos="{x} 0 0" quat=".966 0 -.259 0" size="0.19 0.003" rgba=".9 .9 .3 .45" mass="1e-5" {f}/>',
              "hedge": f'<geom type="box" pos="{x - .33} 0 0" size="0.33 0.03 0.006" rgba=".8 .8 .82 1" mass="1e-5" {f}/>',
              "polesaw": f'<geom type="box" pos="{x - .08} 0 0" size="0.13 0.006 0.035" rgba=".8 .8 .82 1" mass="1e-5" {f}/>',
              "blower": f'<geom type="cylinder" pos="{x - .25} 0 0" quat=".707 0 .707 0" size="0.05 0.25" {grey} mass="1e-5" {f}/>'}[name]
    return s + "</body>"


def mower_xml(x, z):
    f = 'contype="0" conaffinity="0" group="1"'
    M = P.TOOLS["mower"]["mass"]
    gx, gy, gz = MOWER_GRIP[0]
    s = (f'<body name="mower" pos="{x:.4f} 0 {z:.4f}"><freejoint name="mower"/>'
         f'<geom type="box" size="0.30 0.27 0.09" pos="0 0 0.06" mass="{M * .72:.3f}" {f} rgba=".2 .21 .23 1"/>'
         f'<geom type="box" size="0.12 0.09 0.06" pos="0 0 0.21" mass="{M * .16:.3f}" {f} rgba=".35 .72 .22 1"/>')
    for i, q in enumerate((1, -1)):
        s += (f'<geom type="capsule" fromto="-0.27 {q * gy} 0.08 {gx - .25} {q * gy} {gz + .25}" size="0.012" mass="0.8" {f} rgba=".1 .1 .1 1"/>'
              f'<site name="mgrip{i}" pos="{gx} {q * gy} {gz}" size="0.01"/>'
              f'<geom type="sphere" pos="{gx} {q * gy} {gz}" size="0.032" mass="0.001" rgba=".9 .55 .1 1" {f}/>')
    s += f'<geom type="capsule" fromto="{gx - .25} {-gy} {gz + .25} {gx - .25} {gy} {gz + .25}" size="0.012" mass="0.4" {f} rgba=".1 .1 .1 1"/>'
    for a in (1, -1):
        for b in (1, -1):
            s += (f'<body pos="{a * .28} {b * .25} 0"><joint type="hinge" axis="0 1 0" damping="0.02" armature="0.002"/>'
                  f'<geom type="ellipsoid" size="{WHEEL_R} 0.03 {WHEEL_R}" mass="{M * .02:.3f}" contype="2" conaffinity="1" friction="0.8 .01 .001" rgba=".1 .1 .1 1"/></body>')
    return s + '<site name="head" pos="0 0 0" size="0.01"/></body>'


def limb_xml(i, d, visual, extra):
    n = LIMBS[i]
    arm = n[0] == "A"
    end, pre = ("fore", "arm_") if arm else ("tibia", "")
    lo, hi = (JLO_ARM, JHI_ARM) if arm else (JLO, JHI)

    def meshes(b):
        return "".join(f'<geom type="mesh" mesh="{f[:-4]}" rgba="{RGBA[c]}" contype="0" conaffinity="0" group="1" mass="0"/>'
                       for f, c in d["bodies"][b]["meshes"]) if visual else ""

    def joint(k, axis):
        a = MOTORS[i][k]
        return (f'<joint name="{n}_{"yaw pitch knee".split()[k]}" axis="{axis}" range="{lo[k]} {hi[k]}" armature="{a.armature}" '
                'damping="0.3" frictionloss="0.3"/>')
    x, y, _ = ROOT[i]
    tip = (f'<site name="claw_{n}" pos="{LA} {Y_TUBE:.5f} 0" size="0.008"/>' if arm else
           f'<geom name="foot_{n}" type="sphere" pos="{LT} {Y_TUBE:.5f} 0" size="{FOOT_R}" mass="0" contype="2" conaffinity="1" '
           f'friction="0.9 .02 .001" group="{1 if not visual else 3}"/>')
    hull = 'contype="0" conaffinity="0" group="3" mass="0"'
    return (f'<body name="{n}_coxa" pos="{x} {y} 0" euler="0 0 {AZ[i]:.6f}">{_inertial(d["bodies"][pre + "coxa"])}{joint(0, "0 0 1")}{meshes(pre + "coxa")}'
            f'<geom name="{n}_c" type="capsule" fromto="0 0 0 {LC} 0 0" size="0.045" {hull}/>'
            f'<body name="{n}_femur" pos="{LC} 0 0">{_inertial(d["bodies"][pre + "femur"])}{joint(1, "0 -1 0")}{meshes(pre + "femur")}'
            f'<geom name="{n}_f" type="capsule" fromto="0 0 0 {LF} 0 0" size="0.042" {hull}/>'
            f'<body name="{n}_{end}" pos="{LF} 0 0">{_inertial(d["bodies"][end])}{joint(2, "0 -1 0")}{meshes(end)}'
            f'<geom name="{n}_t" type="capsule" fromto="0.06 {Y_TUBE:.4f} 0 {(LA if arm else LT) - .02} {Y_TUBE:.4f} 0" size="{.03 if arm else .018}" {hull}/>'
            f'{tip}{extra}</body></body></body>')


def build(tool="none", visual=False, terrain=False, offscreen=(1920, 1080)):
    d = json.loads((CAD / "mass.json").read_text())
    held = tool not in ("none", "mower")
    limbs = "".join(limb_xml(i, d, visual, tool_xml(tool, visual) if held and LIMBS[i] == "AL" else "") for i in range(8))
    base_mesh = "".join(f'<geom type="mesh" mesh="{f[:-4]}" rgba="{RGBA[c]}" contype="0" conaffinity="0" group="1" mass="0"/>'
                        for f, c in d["bodies"]["base"]["meshes"]) if visual else ""
    assets = ""
    if visual:
        assets = "".join(f'<mesh name="{f[:-4]}" file="{(CAD / "sim_mesh" / f).as_posix()}"/>' for b in d["bodies"].values() for f, _ in b["meshes"])
        assets += ('<texture name="sky" type="skybox" builtin="gradient" rgb1=".62 .78 .92" rgb2=".95 .97 1" width="64" height="384"/>'
                   '<texture name="grass" type="2d" builtin="checker" rgb1=".36 .55 .25" rgb2=".33 .51 .23" width="256" height="256"/>'
                   '<material name="grass" texture="grass" texrepeat="1 1" texuniform="true"/>')
    if terrain:
        assets += '<hfield name="lawn" nrow="101" ncol="101" size="8 8 1 0.5"/>'
    mat = 'material="grass"' if visual else 'rgba=".35 .55 .25 1"'
    ground = (f'<geom name="ground" type="hfield" hfield="lawn" contype="1" conaffinity="2" friction="0.8 .02 .001" {mat}/>' if terrain else
              f'<geom name="ground" type="plane" size="8 8 .1" contype="1" conaffinity="2" friction="0.8 .02 .001" {mat}/>')
    eq = ""
    if held:
        eq = '<equality><connect name="front" site1="front_ball" site2="claw_AR" solref="0.01 1"/></equality>'
    mower = ""
    if tool == "mower":
        mower = mower_xml(0.62 - MOWER_GRIP[0, 0], WHEEL_R)
        eq = ('<equality><connect name="ml" site1="mgrip0" site2="claw_AL" solref="0.01 1"/>'
              '<connect name="mr" site1="mgrip1" site2="claw_AR" solref="0.01 1"/></equality>')
    act = "".join(f'<general name="{n}_{j}" joint="{n}_{j}" gaintype="fixed" biastype="affine" gainprm="{KP[3 * i + k]}" biasprm="0 {-KP[3 * i + k]} {-KV[3 * i + k]}" '
                  f'forcelimited="true" forcerange="{-PEAK[3 * i + k]} {PEAK[3 * i + k]}"/>' for i, n in enumerate(LIMBS) for k, j in enumerate(("yaw", "pitch", "knee")))
    return f'''<mujoco model="bob_v3_{tool}">
<compiler angle="radian" autolimits="true" inertiafromgeom="auto" balanceinertia="true"/>
<option timestep="0.004" integrator="implicitfast" cone="pyramidal" iterations="6" ls_iterations="10"/>
<visual><global offwidth="{offscreen[0]}" offheight="{offscreen[1]}"/><headlight ambient=".45 .45 .45" diffuse=".45 .45 .45"/><quality shadowsize="4096"/><map znear="0.02"/></visual>
<default><geom solref="0.01 1" condim="3"/></default>
<asset>{assets}</asset>
<worldbody><light pos="1 -2 4" dir="-.2 .4 -1" directional="true" diffuse=".6 .6 .58"/>{ground}
<body name="base" pos="0 0 {STAND_H}"><freejoint name="root"/>{_inertial(d["bodies"]["base"])}{base_mesh}
<geom name="hull" type="box" size="0.30 0.17 0.055" pos="0.03 0 0" contype="2" conaffinity="1" group="3" mass="0"/>
<site name="imu"/>{limbs}</body>{mower}</worldbody>{eq}<actuator>{act}</actuator></mujoco>'''


if __name__ == "__main__":
    import mujoco
    for t in TOOLS:
        m = mujoco.MjModel.from_xml_string(build(t))
        print(t, "nq", m.nq, "nv", m.nv, "nu", m.nu, "mass", round(float(m.body_mass.sum()), 2))
    (HERE / "bob_v3.xml").write_text(build("none"))
