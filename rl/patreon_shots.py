"""Landscape (1920x1080) stills and clips of Bob in MuJoCo for Patreon / the README, in the same
movie lighting as cinematic.py.

    .venv/bin/python patreon_shots.py --out media/          stills (*.png) and clips (*.mp4)
    .venv/bin/python patreon_shots.py --out media/ --stills  stills only

Scenes: walking on flat ground (orbiting camera), walking over the rough training terrain, and
climbing a flight of stairs. Uses policies/rocky_walk.npz, the deployed walker.
"""

import argparse
import math
import pathlib
import subprocess

import imageio
import mujoco
import numpy as np

import cinematic
from cinematic import camera_from, ease, key_light, lerp, orbit, yaw_of
from env import RockyBobWalk
from policy import NumpyPolicy
from spec import CONTROL_DT

HERE = pathlib.Path(__file__).resolve().parent
W, H, FPS = 1920, 1080, 25


def cam_flat(u, s):
    # a slow full circle round him while he walks
    return orbit(s["pos"], s["yaw"], lerp(-40, 320, u), lerp(10, 22, ease(u)), 1.35), s["pos"] + [0, 0, 0.03]


def cam_rough(u, s):
    # wide front three-quarter, pulling back to show the terrain
    return orbit(s["pos"], s["yaw"], lerp(-50, -20, u), lerp(14, 30, u), lerp(1.3, 2.2, ease(u))), s["pos"]


def cam_stairs(u, s):
    # from the side of the flight, a little ahead, so the climb reads in profile
    return orbit(s["pos"], s["yaw0"], lerp(-55, -110, u), 20, 1.5), s["pos"] + [0, 0, 0.02]


def cam_hero(u, s):
    return orbit(s["pos"], s["yaw"], lerp(35, 15, u), lerp(4, 8, u), lerp(1.2, 0.95, ease(u))), s["pos"] + [0, 0, 0.05]


# name, seconds, command, camera, env kind, stills at these u
SCENES = [
    ("walk_flat", 12.0, (0.30, 0, 0.0), cam_flat, "flat", (0.12, 0.45, 0.8)),
    ("hero", 4.0, (0.0, 0, 0.0), cam_hero, "flat", (0.99,)),
    ("walk_rough", 10.0, (0.30, 0, 0.0), cam_rough, "rough", (0.3, 0.8)),
    ("stairs", 9.0, (0.30, 0, 0.0), cam_stairs, "stairs", (0.25, 0.5, 0.75)),
]


def build_stairs(e, start=0.7, rise=0.04, tread=0.28, steps=4, width=1.4):
    """A clear flight of stairs straight ahead of him (+x), up to a landing, in the height field."""
    nrow, ncol = e.field_shape
    hx, hy = e.field_half
    x = np.linspace(-hx, hx, ncol)[None, :]
    y = np.linspace(-hy, hy, nrow)[:, None]
    n = np.clip(np.floor((x - start) / tread) + 1, 0, steps)
    field = np.where(np.abs(y) < width / 2, n * rise, 0.0) * np.ones_like(y)
    e.field = field / e.field_max
    e.model.hfield_data[:] = e.field.ravel()


def make_env(kind, seconds, seed):
    e = RockyBobWalk(randomize=False, episode_seconds=seconds + 3, command=(0, 0, 0), pushes=False,
                     terrain_level={"flat": 0.0, "rough": 0.6, "stairs": 0.0}[kind])
    cinematic.W, cinematic.H = W, H
    cinematic.style(e.model)
    if kind != "flat":
        # plain light floor, so the steps and bumps show in the shading (the checker hides them)
        f = e.model.geom("floor").id
        e.model.geom_matid[f] = -1
        e.model.geom_rgba[f] = [0.50, 0.50, 0.52, 1]
    obs, _ = e.reset(seed=seed)
    if kind == "stairs":
        build_stairs(e)
    e.fixed_command = np.zeros(3)
    e.command = np.zeros(3)
    return e, obs


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--policy", default=str(HERE / "policies" / "rocky_walk.npz"))
    p.add_argument("--out", default=str(HERE / "media"))
    p.add_argument("--stills", action="store_true", help="stills only, no video")
    p.add_argument("--only", nargs="*", help="scene names to render")
    args = p.parse_args()
    out = pathlib.Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    policy = NumpyPolicy(args.policy)
    seeds = {"flat": 0, "rough": 4, "stairs": 2}

    env = None
    for name, secs, cmd, camfn, kind, stills in SCENES:
        if args.only and name not in args.only:
            continue
        if env is None or kind != env_kind or name != "hero":
            env, obs = make_env(kind, secs + (4 if name == "walk_flat" else 0), seeds[kind])
            env_kind = kind
            r = mujoco.Renderer(env.model, H, W)
            mujoco.mjr_uploadHField(env.model, r._mjr_context, 0)
            for _ in range(50):
                obs, *_ = env.step(policy(obs))
            pos_s = env.data.qpos[:3].copy()
            yaw_s = yaw_of(env.data.qpos[3:7])
        env.fixed_command = np.array(cmd, float)
        env.command = np.array(cmd, float)
        st = {"p0": pos_s.copy(), "yaw0": yaw_s}
        ff = None
        if not args.stills:
            ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                                   "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-preset", "slow",
                                   "-crf", "18", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                                   str(out / f"bob_{name}.mp4")], stdin=subprocess.PIPE)
        n = int(secs * FPS)
        want = {min(n - 1, int(u * n)) for u in stills}
        spf = int(round(1 / (FPS * CONTROL_DT)))
        for i in range(n):
            for _ in range(spf):
                obs, *_ = env.step(policy(obs))
                pos_s += 0.06 * (env.data.qpos[:3] - pos_s)
                key_light(env.model, pos_s)
                dy = (yaw_of(env.data.qpos[3:7]) - yaw_s + math.pi) % (2 * math.pi) - math.pi
                yaw_s += 0.04 * dy
            if args.stills and i not in want:
                continue
            st.update(pos=pos_s.copy(), yaw=yaw_s)
            cpos, look = camfn(i / max(n - 1, 1), st)
            r.update_scene(env.data, camera=camera_from(np.asarray(cpos, float), np.asarray(look, float)))
            r.scene.flags[mujoco.mjtRndFlag.mjRND_FOG] = 1
            r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 1
            img = r.render()
            if ff:
                g = min(1.0, (i + 1) / 12, (n - i) / 12)   # short fades
                ff.stdin.write((img * g).astype(np.uint8).tobytes())
            if i in want:
                f = out / f"bob_{name}_{sorted(want).index(i) + 1}.png"
                imageio.imwrite(f, img)
                print("wrote", f.name, flush=True)
        if ff:
            ff.stdin.close()
            ff.wait()
            print(f"wrote bob_{name}.mp4", flush=True)


if __name__ == "__main__":
    main()
