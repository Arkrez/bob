"""Film the crab: python render.py out.mp4 policies/crab_walk.npz [--seconds 20]"""
import argparse
import os
import pathlib
import subprocess
import sys

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco   # noqa: E402
import numpy as np   # noqa: E402

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import model as M   # noqa: E402
from env import CrabEnv   # noqa: E402
from eval import Policy   # noqa: E402

SHOTS = [(0, (0, 0, 0)), (1.0, (0, .10, 0)), (5.0, (0, -.10, 0)), (8.5, (.10, 0, 0)), (12.5, (0, 0, .65)), (15.5, (.06, .0, -.4)), (18.5, (0, 0, 0))]
END = 20.0   # seconds


def plants(rng):
    """Seedlings and pebbles for looks only; nothing touches them."""
    s = ""
    for x in np.arange(-.9, 1.3, .16):
        for y in (-.48, .48, .75, -.75):
            h, a = rng.uniform(.05, .11), rng.uniform(0, 3.1)
            px, py = x + rng.uniform(-.03, .03), y + rng.uniform(-.03, .03)
            s += f'<geom type="capsule" fromto="{px} {py} 0 {px} {py} {h}" size=".002" rgba=".36 .55 .22 1" contype="0" conaffinity="0"/>'
            for k in range(4):
                b = a + k * 1.57
                z = h * (.55 + .15 * k)
                s += (f'<geom type="ellipsoid" size=".024 .011 .0025" pos="{px + .02 * np.cos(b)} {py + .02 * np.sin(b)} {z}" euler="0 -.5 {b}" '
                      f'rgba="{.28 + .04 * k} {.58 + .04 * k} .22 1" contype="0" conaffinity="0"/>')
    for _ in range(140):
        x, y, r = rng.uniform(-1, 1.4), rng.uniform(-1, 1), rng.uniform(.003, .011)
        g = rng.uniform(.4, .65)
        s += f'<geom type="ellipsoid" size="{r} {r * .8} {r * .6}" pos="{x} {y} .008" rgba="{g} {g * .95} {g * .88} 1" contype="0" conaffinity="0"/>'
    return s


def main():
    p = argparse.ArgumentParser()
    p.add_argument("out")
    p.add_argument("policy")
    p.add_argument("--size", default="1280x720")
    p.add_argument("--seconds", type=float, default=END)
    a = p.parse_args()
    W, H = map(int, a.size.split("x"))
    pol = Policy(a.policy)
    cmd = lambda i, t: next(c for s, c in reversed(SHOTS) if t >= s - 1e-6)
    import env
    env.EPISODE = 1e9
    e = CrabEnv(1, seed=5, level=.9, randomize=False, pushes=False, command=cmd, slope=0)
    o = e.reset()
    vm = mujoco.MjModel.from_xml_string(M.build(visual=True, scene=plants(np.random.default_rng(3))))
    vm.hfield_data[:] = e.models[0].hfield_data
    d, r = mujoco.MjData(vm), mujoco.Renderer(vm, H, W)
    cam = mujoco.MjvCamera()
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", "25", "-i", "-",
                           "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", a.out], stdin=subprocess.PIPE)
    at = np.array([0, 0, .07])
    for k in range(int(a.seconds * 50)):
        e.next_cmd[0] = 0                                   # follow the shot list at once
        e.step_async(pol(o))
        o, _, _, _ = e.step_wait()
        if k % 2:
            continue
        d.qpos[:] = e.state[0, 1:26]
        mujoco.mj_forward(vm, d)
        t = k * .02
        at += .06 * (np.array([*e.pos[0, :2], e.pos[0, 2] + .015]) - at)
        cam.lookat[:] = at
        cam.distance, cam.elevation, cam.azimuth = .78 - .1 * np.sin(t * .3), -17 - 5 * np.sin(t * .25), 180 + 28 * np.cos(t * .28)
        r.update_scene(d, cam)
        ff.stdin.write(r.render().tobytes())
    ff.stdin.close()
    ff.wait()


if __name__ == "__main__":
    main()
