"""Pictures and clips of Bob V3 working.

    python render.py stills out_dir policy.npz
    python render.py clip trimmer out.mp4 policy.npz        # one tool, 10 s
"""
import os
import sys

os.environ.setdefault("MUJOCO_GL", "egl")
import imageio                      # noqa: E402
import mujoco                       # noqa: E402
import numpy as np                  # noqa: E402
from PIL import Image, ImageDraw, ImageFont   # noqa: E402

import crab_env as C                # noqa: E402
from eval import Policy             # noqa: E402

SCRIPT = {   # what each clip asks for: velocity (forward, left, turn) over time
    "none": lambda i, t: (.40, 0, 0) if t < 4 else (0, .30, 0) if t < 7.5 else (0, 0, .5),
    "trimmer": lambda i, t: (.05, .20, 0) if t % 8 < 4 else (.05, -.20, 0),
    "blower": lambda i, t: (.25, 0, .15 * np.sin(t)),
    "hedge": lambda i, t: (0, .18, 0) if t < 6 else (0, -.18, 0),
    "polesaw": lambda i, t: (.12, 0, 0) if t < 4 else (0, 0, 0),
    "mower": lambda i, t: (.30, 0, 0) if t < 7 else (.22, 0, .12)}
TITLE = {"none": "Walking: forward, sideways, turning", "trimmer": "String trimmer: sweeping sideways", "blower": "Leaf blower (21 N of thrust)",
         "hedge": "Hedge trimmer", "polesaw": "Pole saw, worked side-on", "mower": "Pushing a 31 kg mower (105 N of drag)"}
CAM = {"none": (2.4, 130, -16), "trimmer": (3.1, 125, -14), "blower": (2.7, 125, -14), "hedge": (2.8, 150, -12), "polesaw": (4.0, 160, -8), "mower": (3.2, 120, -15)}


def make(tool, level=.35, seed=3):
    e = C.CrabEnv(1, tools=[tool], visual=True, level=level, pushes=False, randomize=False, fixed=SCRIPT[tool], seed=seed)
    e.force[:] *= 1.0
    C.EPISODE = 1e9
    return e


def camera(e, tool, target=None):
    c = mujoco.MjvCamera()
    c.distance, c.azimuth, c.elevation = CAM[tool]
    p = e.d[0].qpos[:3]
    f = e.H[0] @ np.array([.35 if tool != "none" else 0.05, -.45 if tool == "polesaw" else 0, 0])
    c.lookat[:] = [p[0] + f[0], p[1] + f[1], .38 if tool != "polesaw" else .75]
    return c


def label(im, text):
    im = Image.fromarray(im)
    d = ImageDraw.Draw(im)
    f = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", im.height // 24)
    d.text((im.width // 40, im.height // 30), text, font=f, fill="white", stroke_width=3, stroke_fill=(30, 40, 30))
    return np.asarray(im)


def clip(tool, out, policy, seconds=10):
    e, pol = make(tool), Policy(policy)
    o = e.reset()
    r = mujoco.Renderer(e.m[0], 720, 1280)
    w = imageio.get_writer(out, fps=25, codec="libx264", quality=None, bitrate=None, macro_block_size=8, output_params=["-crf", "23", "-pix_fmt", "yuv420p"])
    e.next_cmd[:] = 0
    for s in range(int(seconds / C.DT)):
        e.next_cmd[:] = 0
        o, *_ = e.step(pol(o))
        if s % 2 == 0:
            r.update_scene(e.d[0], camera(e, tool))
            w.append_data(label(r.render(), TITLE[tool]))
    w.close()
    print(out, "fell" if e.fell[0] else "ok", "speed error", np.round(np.linalg.norm(e.cmd[0, :2] - e.vf[0, :2]), 3))


def stills(out, policy):
    pol, ims = Policy(policy), []
    for tool in C.TOOLS:
        e = make(tool, level=.2)
        o = e.reset()
        for s in range(130):
            e.next_cmd[:] = 0
            o, *_ = e.step(pol(o))
        r = mujoco.Renderer(e.m[0], 720, 1080)
        r.update_scene(e.d[0], camera(e, tool))
        ims.append(label(r.render(), TITLE[tool].split(":")[0].split(",")[0]))
        if tool in ("none", "trimmer"):
            r.close()
            r = mujoco.Renderer(e.m[0], 1080, 1920)
            c = camera(e, tool)
            c.distance *= .8
            r.update_scene(e.d[0], c)
            Image.fromarray(r.render()).save(f"{out}/bob_v3_{tool}.png")
        r.close()
    Image.fromarray(np.vstack([np.hstack(ims[:3]), np.hstack(ims[3:])])).save(f"{out}/bob_v3_tools.png")


if __name__ == "__main__":
    if sys.argv[1] == "clip":
        clip(*sys.argv[2:5])
    else:
        os.makedirs(sys.argv[2], exist_ok=True)
        stills(*sys.argv[2:4])
