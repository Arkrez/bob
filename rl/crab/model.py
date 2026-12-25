"""MuJoCo model of the 6-inch crab, from the CAD's masses (links.json) and the servo's datasheet.

    python model.py        # writes crab.xml and prints its mass
"""
import json
import pathlib

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
K = json.load(open(HERE / "links.json"))
LEGS = ["LF", "LR", "RF", "RR"]
NJ = 3 * len(LEGS)                                                                    # leg servos
_x, _y = [.050, -.050], [.048, .048]
ROOT = np.array([[x, s * y, 0] for s in (1, -1) for x, y in zip(_x, _y)])            # yaw axes
AZ = np.radians([55, 125, -55, -125])                                        # where each leg points at yaw 0
LC, LZ, LF, LT = .035, .008, .050, .090                                              # hip reach, lift-axis height, thigh, shin to the foot's centre
FOOT_R = .0055
R = np.radians
YAW = {"LF": (-12, 32), "LR": (-32, 20), "RF": (-32, 12), "RR": (-20, 32)}             # the hips swing furthest toward the middle, where there is room
LO = np.array([[R(YAW[n][0]), R(-20), R(-130)] for n in LEGS])                        # joint limits, as in the CAD
HI = np.array([[R(YAW[n][1]), R(80), R(-20)] for n in LEGS])
# ST3215 on a 3S pack (datasheet at 12 V): stall 30 kg.cm, 45 rpm, 2.7 A
VOLTS, STALL, FREE, I_STALL, I_IDLE = 12.0, 2.94, 4.71, 2.7, .18   # I_IDLE: no-load current, all gear friction
KP = 30.0                      # N.m/rad: full drive at about 6 degrees of error
IDLE_SERVO, COMPUTER = 0.3, 3.5   # W: each servo's own electronics; computer + camera + converter loss (assumed, not measured)

# Arms: joint origins from the CAD, metres. "r" (right seen from the front) is on the robot's left, +y; "l" is its mirror image
ARMS = {"r": 1, "l": -1}
SHOULDER, LIFT_H, UPPER, RISE, CLAW = (.093, .025, -.0035), .028, .056, .012, (.036, .006, .014)   # RISE: the elbow sits this far above the lift axis
ARM_JOINTS = ["turn", "raise", "elbow", "grip"]
ARM_LO, ARM_HI = R(np.array([-15, -55, -95, 8.])), R(np.array([50, 55, 40, 60.]))        # turn and elbow: + is outward; grip: + opens
TILT_A, TILT_B, SIDE = 0., np.radians(14), .0011                                           # the moving finger leans in, so the tips shut first and hook round a thing
CARRY = R(np.array([31, -25, -60, 8.]))                                                  # claws folded in front like a crab's, for walking
# At 6 V: SC09 (stall 2.3, rated 0.7 kg.cm, 1.0 A, 0.10 s/60 deg); the lift and the claw are STS3032s (4.5, 1.5 kg.cm, 1.2 A, 0.09 s/60 deg)
ARM_STALL, ARM_RATED = np.array([.226, .441, .226, .441]), np.array([.069, .147, .069, .147])
ARM_FREE, ARM_KP = np.array([10.5, 11.6, 10.5, 11.6]), np.array([2.5, 5.0, 2.5, 1.5])


def _inertial(b, c=None):
    I = np.array(b["inertia"])
    return (f'<inertial pos="{" ".join(f"{v:.6f}" for v in b["com"])}" mass="{b["mass"]:.5f}" fullinertia="'
            + " ".join(f"{v:.4e}" for v in (I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2])) + '"/>')


def _rgba(h):
    return " ".join(f"{int(h[i:i + 2], 16) / 255:.3f}" for i in (1, 3, 5)) + " 1"


def arm(n, vis, hide, live):
    """One arm. Held still at CARRY unless live: walking doesn't use it, but does carry its weight."""
    s = ARMS[n]
    ax = [f"0 0 {s}", "0 -1 0", f"0 0 {s}", f"0 0 {s}"]

    def at(j, pos):
        if live:
            return (f'pos="{pos}">', f'<joint name="{ARM_JOINTS[j]}_{n}" axis="{ax[j]}" range="{ARM_LO[j]:.4f} {ARM_HI[j]:.4f}" damping="{ARM_STALL[j] / ARM_FREE[j]:.5f}" '
                    f'armature=".0006" frictionloss="{.08 * ARM_STALL[j]:.4f}"/>')
        return f'pos="{pos}" axisangle="{ax[j]} {CARRY[j]:.5f}">', ""
    b = [at(0, f"{SHOULDER[0]} {s * SHOULDER[1]} {SHOULDER[2]}"), at(1, f"0 0 {LIFT_H}"), at(2, f"{UPPER} 0 {RISE}"), at(3, f"{CLAW[0]} {s * CLAW[1]} {CLAW[2]}")]
    link = lambda k: _inertial(K[f"{k}_{n}"]) + vis(f"{k}_{n}")
    def grip_pad(name, x, y, z, face, tilt):
        """A soft pad as in grip_pad.part: base, end lip and raised sides. It faces +y or -y (outward or inward), with its tip leaning in by `tilt`."""
        c, sn = np.cos(tilt), np.sin(tilt)
        def box(tag, along, up, side, size):
            px, py = x + along * c - up * sn, y + face * (up * c + along * sn)
            return f'<geom {tag} type="box" size="{size}" pos="{px:.5f} {s * py:.5f} {z + side}" axisangle="0 0 1 {s * face * tilt:.5f}" {pad}/>'
        return (box(f'name="pad_{name}_{n}"', 0, .00055, 0, ".013 .00055 .006") + box("", .0116, .00195, 0, ".0012 .00085 .006")
                + "".join(box("", -.001, .0011 + SIDE / 2, k, f".010 {SIDE / 2} .0008") for k in (-.005, .005) if SIDE))

    pad = 'class="pad"' + (f" {hide}" if visual_hidden(hide) else "")
    return f'''
  <body name="shoulder_{n}" {b[0][0]}{b[0][1]}{link("shoulder")}
   <body name="upper_{n}" {b[1][0]}{b[1][1]}{link("upper")}
    <geom type="box" size=".020 .0195 .008" pos=".012 0 0" {hide} class="arm"/>
    <geom type="box" size=".012 .0195 .019" pos=".034 0 .0123" {hide} class="arm"/>
    <body name="palm_{n}" {b[2][0]}{b[2][1]}{link("palm")}
     <geom type="box" size=".018 .009 .017" pos=".008 0 0" {hide} class="arm"/>
     <geom type="box" size=".0095 .0185 .0125" pos=".036 0 -.0045" {hide} class="arm"/>
     <geom type="capsule" fromto=".041 {-s * .0120} -.0045 .048 {-s * .0110} -.0035" size=".0110" {hide} class="arm"/>
     <geom type="capsule" fromto=".054 {-s * .0095} -.001 .073 {-s * .0074} 0" size=".0055" {hide} class="arm"/>
{grip_pad("a", .064, -.0016, 0, 1, TILT_A)}
     <site name="grip_{n}" pos=".064 0 0" size=".002" rgba="0 0 0 0"/>
     <body name="thumb_{n}" {b[3][0]}{b[3][1]}{link("thumb")}
      <geom type="capsule" fromto=".020 {s * .0105} -.008 .030 {s * .0085} -.0115" size=".0095" {hide} class="arm"/>
      <geom type="capsule" fromto=".030 {s * .0030} -.013 .038 {s * .0008} -.0138" size=".0050" {hide} class="arm"/>
{grip_pad("b", .028, -.0044, -.014, -1, TILT_B)}
     </body></body></body></body>'''


def visual_hidden(hide):
    return "0 0 0 0" in hide


def build(visual=False, terrain=True, scene="", live=False):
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
    arms = "".join(arm(n, vis, hide, live) for n in ARMS)
    if live:
        for n in ARMS:
            for j, k in enumerate(ARM_JOINTS):
                top = ARM_RATED[j] if k == "grip" else ARM_STALL[j]          # the claw squeezes no harder than it can keep up
                act += f'<position name="{k}_{n}" joint="{k}_{n}" kp="{ARM_KP[j]}" forcerange="{-top} {top}"/>'
                sens += f'<actuatorfrc actuator="{k}_{n}"/>'
    meshes = "".join(f'<mesh name="{m}" file="{m}.stl" inertia="shell"/>' for l in K if l != "total" for m, _ in K[l]["visual"]) if visual else ""
    ground = ('<geom name="floor" type="hfield" hfield="lawn" material="soil" friction=".8 .01 .001" contype="1" conaffinity="15" condim="3"/>' if terrain else
              '<geom name="floor" type="plane" size="6 6 .1" material="soil" friction=".8 .01 .001" contype="1" conaffinity="15" condim="3"/>')
    return f'''<mujoco model="crab">
 <compiler angle="radian" meshdir="{HERE / "mesh"}" autolimits="true"/>
 <option timestep="0.004" integrator="implicitfast" iterations="8" ls_iterations="10" cone="pyramidal"/>
 <visual><global offwidth="1920" offheight="1080" fovy="35"/><quality shadowsize="4096"/><map znear=".005"/><headlight ambient=".35 .35 .35" diffuse=".35 .35 .35" specular="0 0 0"/></visual>
 <default><joint damping="{STALL / FREE:.4f}" armature="0.012" frictionloss="{I_IDLE / I_STALL * STALL:.3f}"/>
  <default class="vis"><geom contype="0" conaffinity="0" group="1" mass="0"/></default>
  <default class="body"><geom contype="4" conaffinity="1" mass="0" condim="3"/></default>
  <default class="leg"><geom contype="2" conaffinity="3" mass="0" condim="3" friction=".3"/></default>
  <default class="arm"><geom contype="8" conaffinity="9" mass="0" condim="3" friction=".4"/></default>
  <default class="pad"><geom contype="8" conaffinity="9" mass="0" condim="4" friction="1 .02 .001" solref=".008 1" solimp=".9 .97 .001"/></default>
  <default class="foot"><geom contype="2" conaffinity="1" mass="0" condim="3" friction=".8 .01 .001" solref=".01 1"/></default></default>
 <asset>{meshes}<hfield name="lawn" nrow="101" ncol="101" size="2.5 2.5 .1 .05"/>
  <texture name="sky" type="skybox" builtin="gradient" rgb1=".78 .88 .95" rgb2=".95 .97 .98" width="256" height="256"/>
  <texture name="soil" type="2d" builtin="flat" mark="random" markrgb=".52 .43 .33" random=".25" rgb1=".44 .35 .26" width="512" height="512"/>
  <material name="soil" texture="soil" texrepeat="6 6" texuniform="false" specular="0" shininess="0"/></asset>
 <worldbody><light pos=".6 -.8 2" dir="-.25 .35 -1" directional="true" diffuse=".75 .72 .66" castshadow="true"/>
  {ground}{scene}
  <body name="base" pos="0 0 .07"><freejoint/>{_inertial(K["base"])}{vis("base")}
   <geom name="hull" type="box" size=".062 .056 .021" pos="0 0 -.0005" {hide} class="body"/>
   <geom type="box" size=".066 .066 .020" pos="0 0 .044" {hide} class="body"/>
   <geom type="cylinder" size=".028 .003" pos="0 0 -.0225" {hide} class="body"/>
   <geom type="box" size=".016 .037 .008" pos=".087 0 -.0235" {hide} class="body"/>{legs}{arms}
  </body></worldbody>
 <contact>{"".join(f'<exclude body1="base" body2="thigh_{n}"/>' for n in LEGS)}</contact>
 <actuator>{act}</actuator><sensor>{sens}</sensor></mujoco>'''


if __name__ == "__main__":
    import mujoco
    xml = build(terrain=False)
    m = mujoco.MjModel.from_xml_string(xml)
    (HERE / "crab.xml").write_text(xml.replace(str(HERE / "mesh"), "mesh"))
    print(f"{m.body_mass.sum():.3f} kg, {m.nu} servos, {m.nsensordata} sensor values")
