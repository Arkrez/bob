"""A short vertical (1080x1920) clip of Bob walking in MuJoCo with movie-style camera shots, for social media.

    .venv/bin/python cinematic.py                       writes bob_cinematic.mp4 (~22 s, 25 fps)
    .venv/bin/python cinematic.py --out x.mp4 --preview  a few still frames (preview_*.png) instead

Uses policies/rocky_walk.npz, the deployed walker. The camera is scripted shot by shot (SHOTS below);
each shot also sets what Bob is told to do (forward speed, turn rate). The camera follows a smoothed
copy of his position so the gait's bob and sway don't shake the picture.
"""

import argparse
import math
import pathlib
import subprocess

import mujoco
import numpy as np

from env import RockyBobWalk
from policy import NumpyPolicy
from spec import CONTROL_DT

HERE = pathlib.Path(__file__).resolve().parent
W, H, FPS = 1080, 1920, 25


def ease(u):
    u = min(max(u, 0.0), 1.0)
    return u * u * (3 - 2 * u)


def lerp(a, b, u):
    return a + (b - a) * u


def orbit(target, yaw, az_deg, el_deg, dist):
    """Camera position at az_deg around his heading (0 = in front, 180 = behind), el_deg above."""
    a = yaw + math.radians(az_deg)
    el = math.radians(el_deg)
    return target + dist * np.array([math.cos(a) * math.cos(el), math.sin(a) * math.cos(el), math.sin(el)])


# Each shot: seconds, Bob's command (vx, vy, wz), and camera(u, s) -> (camera position, look-at point),
# where u runs 0..1 over the shot and s is the smoothed state (pos, yaw, plus the shot's start values).
def shot_approach(u, s):
    # Low, almost on the floor, in his path: he walks up to the lens. The camera stays put.
    look = s["pos"] + [0, 0, 0.06]
    return s["p0"] + s["f0"] * 2.0 + [0, 0, 0.035] + s["l0"] * 0.10, look


def shot_orbit(u, s):
    # Half circle round him at chest height while he walks.
    return orbit(s["pos"], s["yaw"], lerp(30, 210, ease(u)), lerp(8, 18, u), 1.5), s["pos"] + [0, 0, 0.04]


def shot_legs(u, s):
    # Close, low front three-quarter on the legs, tracking along with him.
    return orbit(s["pos"], s["yaw"], lerp(-75, -50, u), 4, lerp(1.0, 0.85, u)), s["pos"] + [0, 0, -0.04]


def shot_crane(u, s):
    # He turns on the spot; the camera rises from a low three-quarter to straight overhead, spinning slowly.
    return (orbit(s["pos"], s["yaw0"], lerp(135, 45, u), lerp(15, 82, ease(u)), lerp(0.95, 1.6, ease(u))),
            s["pos"] + [0, 0, 0.02])


def shot_follow(u, s):
    # Behind and low as he heads off, then pull up and back to a wide shot of him going away.
    return (orbit(s["pos"], s["yaw"], 180, lerp(5, 32, ease(u)), lerp(1.15, 2.8, ease(u))),
            s["pos"] + [0, 0, lerp(0.05, 0.0, u)])


def shot_hero(u, s):
    # He stops; slow push in on his face (the mustache side) from slightly below.
    return orbit(s["pos"], s["yaw"], lerp(30, 8, u), lerp(2, 6, u), lerp(1.5, 0.95, ease(u))), s["pos"] + [0, 0, 0.05]


SHOTS = [
    (4.0, (0.30, 0, 0), shot_approach),
    (4.0, (0.30, 0, 0), shot_orbit),
    (3.0, (0.30, 0, 0), shot_legs),
    (4.0, (0.00, 0, 0.8), shot_crane),
    (4.0, (0.30, 0, 0), shot_follow),
    (3.5, (0.00, 0, 0), shot_hero),
]


def camera_from(pos, look):
    f = look - pos
    dist = float(np.linalg.norm(f))
    f /= dist
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = look
    cam.distance = dist
    cam.azimuth = math.degrees(math.atan2(f[1], f[0]))
    cam.elevation = math.degrees(math.asin(f[2]))
    return cam


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def style(model):
    """Movie lighting: a low warm key from the side (long shadows), softer headlight, haze in the distance."""
    model.vis.global_.offwidth, model.vis.global_.offheight = W, H
    model.vis.global_.fovy = 38
    model.stat.extent = 2.0          # the 12 m terrain made it 115, which smears shadows and pushes fog away
    model.vis.map.znear = 0.0005
    model.vis.map.fogstart, model.vis.map.fogend = 1.5, 4.5   # x extent: haze from 3 m, gone by 9 m
    model.vis.rgba.fog[:] = [0.13, 0.14, 0.18, 1]
    model.vis.headlight.ambient[:] = [0.18, 0.18, 0.2]
    model.vis.headlight.diffuse[:] = [0.25, 0.25, 0.27]
    model.vis.quality.shadowsize = 8192
    model.light_type[0] = mujoco.mjtLightType.mjLIGHT_SPOT   # a spot that follows him (key_light): crisp shadows
    model.light_cutoff[0] = 28
    model.light_exponent[0] = 4
    model.light_attenuation[0] = [1, 0, 0]
    model.light_diffuse[0] = [1.05, 0.93, 0.8]
    model.light_castshadow[0] = 1


KEY = np.array([-1.6, 1.1, 1.9])   # key light offset from him (world frame): high, from the side


def key_light(model, target):
    model.light_pos[0] = target + KEY
    model.light_dir[0] = -KEY / np.linalg.norm(KEY)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--policy", default=str(HERE / "policies" / "rocky_walk.npz"))
    p.add_argument("--out", default=str(HERE / "bob_cinematic.mp4"))
    p.add_argument("--preview", action="store_true", help="save one still per shot instead of a video")
    args = p.parse_args()

    total = sum(s[0] for s in SHOTS)
    policy = NumpyPolicy(args.policy)
    env = RockyBobWalk(randomize=False, episode_seconds=total + 2, command=(0, 0, 0), terrain_level=0.0, pushes=False)
    style(env.model)
    obs, _ = env.reset(seed=0)
    renderer = mujoco.Renderer(env.model, H, W)
    mujoco.mjr_uploadHField(env.model, renderer._mjr_context, 0)

    # settle into a stand
    for _ in range(50):
        obs, *_ = env.step(policy(obs))

    ff = None
    if not args.preview:
        ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                               "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-preset", "slow",
                               "-crf", "17", "-pix_fmt", "yuv420p", "-movflags", "+faststart", args.out],
                              stdin=subprocess.PIPE)

    pos_s = env.data.qpos[:3].copy()
    yaw_s = yaw_of(env.data.qpos[3:7])
    steps_per_frame = int(round(1 / (FPS * CONTROL_DT)))
    frame_i = 0
    for k, (secs, cmd, camfn) in enumerate(SHOTS):
        env.command = np.array(cmd, float)
        yaw0 = yaw_s
        st = {"p0": pos_s.copy(), "f0": np.array([math.cos(yaw0), math.sin(yaw0), 0]),
              "l0": np.array([-math.sin(yaw0), math.cos(yaw0), 0]), "yaw0": yaw0}
        n = int(secs * FPS)
        for i in range(n):
            for _ in range(steps_per_frame):
                obs, *_ = env.step(policy(obs))
                pos_s += 0.06 * (env.data.qpos[:3] - pos_s)
                key_light(env.model, pos_s)
                dy = (yaw_of(env.data.qpos[3:7]) - yaw_s + math.pi) % (2 * math.pi) - math.pi
                yaw_s += 0.04 * dy
            u = i / max(n - 1, 1)
            t = frame_i / FPS
            frame_i += 1
            if args.preview and i not in (0, n // 2, n - 1):
                continue
            st.update(pos=pos_s.copy(), yaw=yaw_s)
            cpos, look = camfn(u, st)
            renderer.update_scene(env.data, camera=camera_from(np.asarray(cpos, float), np.asarray(look, float)))
            renderer.scene.flags[mujoco.mjtRndFlag.mjRND_FOG] = 1
            renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 1
            img = renderer.render()
            # fade in from black over the first 0.6 s, out over the last 0.8 s
            g = min(1.0, t / 0.6, (total - t) / 0.8)
            if g < 1:
                img = (img * max(g, 0)).astype(np.uint8)
            if args.preview:
                import imageio
                name = pathlib.Path(args.out).parent / f"preview_{k}_{i:03d}.png"
                imageio.imwrite(name, img)
                print("wrote", name.name)
            else:
                ff.stdin.write(img.tobytes())
    if ff:
        ff.stdin.close()
        ff.wait()
        print(f"wrote {args.out} ({frame_i / FPS:.1f} s)")


if __name__ == "__main__":
    main()
