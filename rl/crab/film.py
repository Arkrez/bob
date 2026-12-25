"""The grabbing video: walk up to two stones, pick up one in each claw, carry them to a tray and drop them in. Called by grab.py --video."""
import subprocess

import mujoco
import numpy as np

import grab as G
import model as M
from render import plants

STONES = [(.36, .032), (.365, -.031)]
TRAY = (.62, .10)
W, H = 1280, 720


def tray(x, y, r=.06, h=.02):
    s = f'<geom type="cylinder" size="{r} .0015" pos="{x} {y} .0015" rgba=".80 .45 .30 1" contype="1" conaffinity="15"/>'
    for a in np.arange(0, 2 * np.pi, np.pi / 12):
        s += (f'<geom type="box" size=".002 {r * .14} {h / 2}" pos="{x + r * np.cos(a)} {y + r * np.sin(a)} {h / 2}" euler="0 0 {a}" rgba=".80 .45 .30 1" contype="1" conaffinity="15"/>')
    return s


def grab(out):
    things = "".join(G.stone("stone", .02, .035, p, .7, f"stone{i}", c) for i, (p, c) in enumerate(zip(STONES, (".70 .68 .64 1", ".55 .57 .62 1"))))
    c = G.Crab(things, plants(np.random.default_rng(3)) + tray(*TRAY), visual=True)
    r = mujoco.Renderer(c.m, H, W)
    cam = mujoco.MjvCamera()
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", "25", "-i", "-",
                           "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", out], stdin=subprocess.PIPE)
    at, k = np.array([.08, 0, .07]), [0]

    def frame():
        k[0] += 1
        if k[0] % 2:
            return
        t = k[0] * G.DT
        at[:] += .05 * (c.d.body("base").xpos + [.05, 0, .01] - at)
        cam.lookat[:] = at
        cam.distance, cam.elevation, cam.azimuth = .68, -20, 215 + 14 * np.sin(t * .22)
        r.update_scene(c.d, cam)
        ff.stdin.write(r.render().tobytes())
    c.frames = frame

    def pose():
        b = c.d.body("base")
        R = b.xmat.reshape(3, 3)
        return b.xpos[:2].copy(), np.arctan2(R[1, 0], R[0, 0])

    def go(x, y, limit=9.):
        """Walk to a spot, facing +x, steering on where the crab is."""
        for _ in range(round(limit / G.DT)):
            p, yaw = pose()
            e = np.array([x, y]) - p
            if np.hypot(*e) < .003 and abs(yaw) < .02:
                break
            e = np.array([np.cos(yaw) * e[0] + np.sin(yaw) * e[1], -np.sin(yaw) * e[0] + np.cos(yaw) * e[1]])
            v = np.clip(1.6 * e, -.09, .09)
            c.want[:] = [*(v + np.sign(v) * .008), np.clip(-1.5 * yaw, -.4, .4)]
            c.step()
        c.want[:] = 0
        c.run(.7)

    c.run(.8)
    go(STONES[0][0] - M.SHOULDER[0] - G.SWEET[0], 0)
    for i, n in enumerate("rl"):
        ok = G.pick(c, n, c.d.body(f"stone{i}").xpos[:2], .02)
        print(n, "reached", ok, "held", np.linalg.norm(c.d.body(f"stone{i}").xpos - c.d.site(f"grip_{n}").xpos).round(3))
    go(TRAY[0] - .182, TRAY[1])
    print("at", pose(), [np.linalg.norm(c.d.body(f"stone{i}").xpos - c.d.site(f"grip_{n}").xpos).round(3) for i, n in enumerate("rl")])
    for n in "rl":
        s = M.ARMS[n]
        print(n, "over tray", any(c.reach(n, [TRAY[0], TRAY[1] + s * .022, z], .013) for z in (.05, .055, .06, .065, .07, .08)))
    c.run(1.6)
    for n in "rl":
        c.goal[n][3] = np.radians(45)
    c.run(1.0)
    for n in "rl":
        c.goal[n][:] = M.CARRY
    c.run(1.2)
    for i in range(2):
        print("stone", i, "from the tray's middle", np.linalg.norm(c.d.body(f"stone{i}").xpos[:2] - TRAY).round(3), "height", c.d.body(f"stone{i}").xpos[2].round(3))
    c.want[:] = [0, 0, .5]
    c.run(1.6)
    c.want[:] = 0
    c.run(.6)
    print("seconds", k[0] * G.DT)
    ff.stdin.close()
    ff.wait()
