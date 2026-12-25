"""MuJoCo model of the 6-inch crab, from the CAD's masses (links.json) and the servo's datasheet.

    python model.py        # writes crab.xml and prints its mass
"""
import json
import pathlib

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
K = json.load(open(HERE / "links.json"))
LEGS = ["LF", "LM", "LR", "RF", "RM", "RR"]
_x, _y = [.050, 0, -.050], [.048, .060, .048]
ROOT = np.array([[x, s * y, 0] for s in (1, -1) for x, y in zip(_x, _y)])            # yaw axes
AZ = np.radians([55, 90, 125, -55, -90, -125])                                        # where each leg points at yaw 0
LC, LZ, LF, LT = .035, .008, .050, .090                                              # hip reach, lift-axis height, thigh, shin to the foot's centre
FOOT_R = .0055
R = np.radians
LO = np.array([[R(-12 if n == "LF" else -20), R(-20), R(-130)] for n in LEGS])        # joint limits, as in the CAD
HI = np.array([[R(12 if n == "RF" else 20), R(80), R(-20)] for n in LEGS])
# ST3215 on a 3S pack (datasheet at 12 V): stall 30 kg.cm, 45 rpm, 2.7 A
VOLTS, STALL, FREE, I_STALL, I_IDLE = 12.0, 2.94, 4.71, 2.7, .18   # I_IDLE: no-load current, all gear friction
KP = 30.0                      # N.m/rad: full drive at about 6 degrees of error
IDLE_SERVO, COMPUTER = 0.3, 3.5   # W: each servo's own electronics; computer + camera + converter loss (assumed, not measured)


def _inertial(b, c=None):
    I = np.array(b["inertia"])
    return (f'<inertial pos="{" ".join(f"{v:.6f}" for v in b["com"])}" mass="{b["mass"]:.5f}" fullinertia="'
            + " ".join(f"{v:.4e}" for v in (I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2])) + '"/>')


def _rgba(h):
    return " ".join(f"{int(h[i:i + 2], 16) / 255:.3f}" for i in (1, 3, 5)) + " 1"


def build(visual=False, terrain=True, scene=""):
    vis = lambda link: "".join(f'<geom type="mesh" mesh="{m}" rgba="{_rgba(c)}" class="vis"/>' for m, c in K[link]["visual"]) if visual else ""
    hide = 'rgba="0 0 0 0"' if visual else 'rgba=".94 .4 .25 1"'
    legs = act = sens = ""
    for i, n in enumerate(LEGS):
        a = AZ[i] / 2
        lim = lambda j: f'range="{LO[i, j]:.4f} {HI[i, j]:.4f}"'
        legs += f'''
  <body name="hip_{n}" pos="{ROOT[i, 0]} {ROOT[i, 1]} 0" quat="{np.cos(a):.8f} 0 0 {np.sin(a):.8f}">{_inertial(K["hip"])}{vis("hip")}
   <joint name="yaw_{n}" axis="0 0 1" {lim(0)}/>
   <geom type="box" size=".0145 .0195 .0245" pos="{LC} 0 -.0065" {hide} class="body"/>
   <body name="thigh_{n}" pos="{LC} 0 {LZ}">{_inertial(K["thigh"])}{vis("thigh")}
    <joint name="lift_{n}" axis="0 -1 0" {lim(1)}/>
    <geom type="box" size=".025 .025 .008" pos="{LF / 2} 0 .002" {hide} class="leg"/>
    <body name="shin_{n}" pos="{LF} 0 0">{_inertial(K["shin"])}{vis("shin")}
     <joint name="knee_{n}" axis="0 -1 0" {lim(2)}/>
     <geom type="box" size=".0235 .0235 .0125" pos=".0135 0 0" {hide} class="leg"/>
     <geom type="capsule" fromto=".04 0 .002 .078 0 0" size=".007" {hide} class="leg"/>
     <geom name="foot_{n}" type="sphere" size="{FOOT_R}" pos="{LT} 0 0" {hide if visual else 'rgba="1 .95 .86 1"'} class="foot"/>
     <site name="foot_{n}" pos="{LT} 0 0" size=".0075" rgba="0 0 0 0"/>
    </body></body></body>'''
        for j in ("yaw", "lift", "knee"):
            act += f'<position name="{j}_{n}" joint="{j}_{n}" kp="{KP}" forcerange="{-STALL} {STALL}"/>'
        sens += f'<framepos objtype="site" objname="foot_{n}"/>'
    for i, n in enumerate(LEGS):
        sens += f'<touch site="foot_{n}"/>'
    for n in LEGS:
        for j in ("yaw", "lift", "knee"):
            sens += f'<actuatorfrc actuator="{j}_{n}"/>'
    meshes = "".join(f'<mesh name="{m}" file="{m}.stl" inertia="shell"/>' for l in ("base", "hip", "thigh", "shin") for m, _ in K[l]["visual"]) if visual else ""
    ground = ('<geom name="floor" type="hfield" hfield="lawn" material="soil" friction=".8 .01 .001" contype="1" conaffinity="7" condim="3"/>' if terrain else
              '<geom name="floor" type="plane" size="6 6 .1" material="soil" friction=".8 .01 .001" contype="1" conaffinity="7" condim="3"/>')
    return f'''<mujoco model="crab">
 <compiler angle="radian" meshdir="{HERE / "mesh"}" autolimits="true"/>
 <option timestep="0.004" integrator="implicitfast" iterations="8" ls_iterations="10" cone="pyramidal"/>
 <visual><global offwidth="1920" offheight="1080" fovy="35"/><quality shadowsize="4096"/><map znear=".005"/><headlight ambient=".35 .35 .35" diffuse=".35 .35 .35" specular="0 0 0"/></visual>
 <default><joint damping="{STALL / FREE:.4f}" armature="0.012" frictionloss="{I_IDLE / I_STALL * STALL:.3f}"/>
  <default class="vis"><geom contype="0" conaffinity="0" group="1" mass="0"/></default>
  <default class="body"><geom contype="4" conaffinity="1" mass="0" condim="3"/></default>
  <default class="leg"><geom contype="2" conaffinity="3" mass="0" condim="3" friction=".3"/></default>
  <default class="foot"><geom contype="2" conaffinity="1" mass="0" condim="3" friction=".8 .01 .001" solref=".01 1"/></default></default>
 <asset>{meshes}<hfield name="lawn" nrow="101" ncol="101" size="2.5 2.5 .1 .05"/>
  <texture name="sky" type="skybox" builtin="gradient" rgb1=".78 .88 .95" rgb2=".95 .97 .98" width="256" height="256"/>
  <texture name="soil" type="2d" builtin="flat" mark="random" markrgb=".52 .43 .33" random=".25" rgb1=".44 .35 .26" width="512" height="512"/>
  <material name="soil" texture="soil" texrepeat="6 6" texuniform="false" specular="0" shininess="0"/></asset>
 <worldbody><light pos=".6 -.8 2" dir="-.25 .35 -1" directional="true" diffuse=".75 .72 .66" castshadow="true"/>
  {ground}{scene}
  <body name="base" pos="0 0 .07"><freejoint/>{_inertial(K["base"])}{vis("base")}
   <geom name="hull" type="box" size=".062 .056 .021" pos="0 0 -.0005" {hide} class="body"/>
   <geom type="ellipsoid" size=".074 .074 .045" pos="0 0 .025" {hide} class="body"/>
   <geom type="cylinder" size=".028 .003" pos="0 0 -.0225" {hide} class="body"/>{legs}
  </body></worldbody>
 <contact>{"".join(f'<exclude body1="base" body2="thigh_{n}"/>' for n in LEGS)}</contact>
 <actuator>{act}</actuator><sensor>{sens}</sensor></mujoco>'''


if __name__ == "__main__":
    import mujoco
    xml = build(terrain=False)
    m = mujoco.MjModel.from_xml_string(xml)
    (HERE / "crab.xml").write_text(xml.replace(str(HERE / "mesh"), "mesh"))
    print(f"{m.body_mass.sum():.3f} kg, {m.nu} servos, {m.nsensordata} sensor values")
