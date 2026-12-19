"""Studio renders of the printed parts (stl/*.stl) for Patreon and the README: each part alone on a
soft backdrop, plus a grid sheet of all of them. Rendered with MuJoCo, so no Blender needed.

    python render_studio.py --out media/          one PNG per part and parts_sheet.png
    python render_studio.py --out media/ --stl a.stl b.stl   just these files

Set MUJOCO_GL=egl (Linux, no display) or leave it unset on a Mac.
"""

import argparse
import math
import pathlib

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = pathlib.Path(__file__).resolve().parent
PARTS = [("rock_base", "Rock base"), ("rock_lid", "Rock lid (lifts off)"), ("mustache", "Mustache"),
         ("hip_pod", "Hip pod"), ("coxa", "Coxa v2 (hip yaw)"), ("femur", "Femur"), ("tibia", "Tibia"), ("foot", "Foot (TPU)")]
W, H = 1600, 1200

XML = """
<mujoco>
  <asset>
    <mesh name="part" file="{stl}" scale="0.001 0.001 0.001"/>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.93 0.93 0.95" rgb2="0.62 0.64 0.70" width="512" height="512"/>
    <material name="petg" rgba="{rgba}" specular="0.35" shininess="0.4"/>
    <material name="floor" rgba="0.86 0.86 0.88 1" reflectance="0"/>
  </asset>
  <visual>
    <global offwidth="{w}" offheight="{h}" fovy="30"/>
    <quality shadowsize="8192" offsamples="8"/>
    <headlight ambient="0.32 0.32 0.34" diffuse="0.35 0.35 0.36" specular="0.1 0.1 0.1"/>
    <map znear="0.001"/>
  </visual>
  <worldbody>
    <light pos="-0.4 -0.5 0.9" dir="0.4 0.5 -0.9" diffuse="0.75 0.72 0.68" castshadow="true" cutoff="40" exponent="2"/>
    <light pos="0.6 0.3 0.4" dir="-0.6 -0.3 -0.4" diffuse="0.25 0.27 0.32" castshadow="false"/>
    <geom type="plane" size="40 40 0.01" material="floor"/>
    <body name="b"><geom name="g" type="mesh" mesh="part" material="petg"/></body>
  </worldbody>
</mujoco>
"""


def render(stl, rgba=(0.62, 0.57, 0.51, 1), az=-50, el=-22):
    xml = XML.format(stl=pathlib.Path(stl).resolve(), rgba=" ".join(map(str, rgba)), w=W, h=H)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    # sit the part on the floor, centred
    v = m.mesh_vert.reshape(-1, 3)
    q = m.geom_quat[m.geom("g").id]
    R = np.zeros(9); mujoco.mju_quat2Mat(R, q); R = R.reshape(3, 3)
    pts = v @ R.T + m.geom_pos[m.geom("g").id]
    lo, hi = pts.min(0), pts.max(0)
    m.body_pos[m.body("b").id] = [-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2] + 0.0005]
    mujoco.mj_forward(m, d)
    size = hi - lo
    r = float(np.linalg.norm(size)) / 2
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0, 0, size[2] / 2]
    cam.distance = r / math.tan(math.radians(15)) * 1.15
    cam.azimuth, cam.elevation = az, el
    with mujoco.Renderer(m, H, W) as rr:
        rr.update_scene(d, camera=cam)
        rr.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 1
        img = rr.render()
    return Image.fromarray(img), size * 1000


def font(px):
    for f in ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/System/Library/Fonts/Helvetica.ttc",
              "C:/Windows/Fonts/arial.ttf"):
        try:
            return ImageFont.truetype(f, px)
        except OSError:
            pass
    return ImageFont.load_default()


def label(img, title, size):
    d = ImageDraw.Draw(img)
    d.text((40, 30), title, fill=(30, 30, 34), font=font(56))
    d.text((40, 100), f"{size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f} mm", fill=(70, 70, 78), font=font(36))
    return img


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", default=str(HERE / "media"))
    p.add_argument("--stl", nargs="*", help="render these files instead of the standard parts")
    args = p.parse_args()
    out = pathlib.Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    jobs = ([(pathlib.Path(s), pathlib.Path(s).stem.replace("_", " ")) for s in args.stl] if args.stl
            else [(HERE / "stl" / f"{n}.stl", t) for n, t in PARTS])
    tiles = []
    for path, title in jobs:
        rgba = (0.16, 0.16, 0.18, 1) if "foot" in path.stem or "mustache" in path.stem else (0.62, 0.57, 0.51, 1)
        img, size = render(path, rgba)
        img = label(img, title, size)
        img.save(out / f"part_{path.stem}.png")
        print("wrote", f"part_{path.stem}.png", flush=True)
        tiles.append(img)
    if not args.stl:
        cols, tw, th = 4, W // 2, H // 2
        sheet = Image.new("RGB", (cols * tw, math.ceil(len(tiles) / cols) * th), "white")
        for i, t in enumerate(tiles):
            sheet.paste(t.resize((tw, th), Image.LANCZOS), ((i % cols) * tw, (i // cols) * th))
        sheet.save(out / "parts_sheet.png")
        print("wrote parts_sheet.png")


if __name__ == "__main__":
    main()
