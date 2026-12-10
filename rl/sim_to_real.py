#!/usr/bin/env python3
"""Walk Bob in MuJoCo on your computer and play the sim's 12 joint targets on the real robot, live.

    .venv/bin/python sim_to_real.py                        # PS4 pad (pygame) drives the sim; targets -> 10.0.0.97
    .venv/bin/mjpython sim_to_real.py --viewer             # same, with the 3D window (macOS needs mjpython)
    .venv/bin/python sim_to_real.py --cmd 0.1 0 0          # no pad: walk forward at 0.1 m/s

On the Pi, rl/real_mirror.py receives them and drives the servos (stop the servo page first). No IMU, no ROS:
the policy only ever sees the sim, and the real legs copy the sim's joint targets (open loop). So it is for
watching the real legs move the way the sim's do, with Bob held up or resting on a box.

Pad: X walk (sticks live), O stand still, PS freeze (stops sending: the real legs hold where they are; the
first move after a pause is slow again). Ctrl-C stops sending too. The pad is read by ps4_teleop.py in a child
process that sends here over local UDP: on macOS pygame needs its own main thread, and so does the viewer.
"""

import argparse
import json
import pathlib
import socket
import subprocess
import sys
import time

import numpy as np

from env import RockyBobWalk
from policy import NumpyPolicy
from spec import CONTROL_DT

PORT = 9871
PAD_PORT = 8768     # ps4_teleop.py --udp -> here


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--policy", default="policies/rocky_walk.npz")
    p.add_argument("--to", default="10.0.0.97", help="the Pi (HOST or HOST:PORT)")
    p.add_argument("--cmd", type=float, nargs=3, metavar=("VX", "VY", "WZ"), help="fixed command, no pad")
    p.add_argument("--scale", type=float, default=0.5, help="pad speeds x this (0.5 = half, for a first try)")
    p.add_argument("--viewer", action="store_true")
    a = p.parse_args()

    host, _, port = a.to.partition(":")
    addr = (host, int(port or PORT))
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    policy = NumpyPolicy(pathlib.Path(__file__).resolve().parent / a.policy)
    env = RockyBobWalk(randomize=False, episode_seconds=1e9, command=[0.0, 0.0, 0.0])
    obs, _ = env.reset(seed=0)

    pad = child = None
    if a.cmd is None:
        pad = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        pad.bind(("127.0.0.1", PAD_PORT))
        pad.setblocking(False)
        child = subprocess.Popen([str(pathlib.Path(sys.prefix) / "bin" / "python"), str(pathlib.Path(__file__).resolve().parent / "ps4_teleop.py"),
                                  "--udp", f"127.0.0.1:{PAD_PORT}", "--scale", str(a.scale)])
    cmd, cmd_at = np.zeros(3), 0.0
    frozen = False
    viewer = None
    if a.viewer:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(env.model, env.data)

    seq, nxt = 0, time.monotonic()
    try:
        while viewer is None or viewer.is_running():
            if pad is not None:
                while True:
                    try:
                        msg = json.loads(pad.recv(1024))
                    except BlockingIOError:
                        break
                    except ValueError:
                        continue
                    if "cmd" in msg:
                        cmd, cmd_at = np.array(msg["cmd"], dtype=float), time.monotonic()
                    if msg.get("mode") == "estop":
                        frozen = True
                    elif msg.get("mode") in ("walk", "sit"):
                        frozen = False
                if time.monotonic() - cmd_at > 1.0:   # pad quiet (sticks let go, or gone): stand still
                    cmd = np.zeros(3)
            else:
                cmd = np.array(a.cmd)
            env.command = cmd
            env.fixed_command = cmd
            obs, _, done, _, _ = env.step(policy(obs))
            if done:
                print("the sim fell; resetting", flush=True)
                obs, _ = env.reset()
            if not frozen:
                seq += 1
                sock.sendto(json.dumps({"seq": seq, "q": [round(float(x), 4) for x in env.data.ctrl]}).encode(), addr)
            if viewer is not None:
                viewer.sync()
            nxt += CONTROL_DT
            time.sleep(max(0.0, nxt - time.monotonic()))
            if time.monotonic() - nxt > 0.5:
                nxt = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        if child is not None:
            child.terminate()
    print("stopped sending; the real legs hold their last pose", flush=True)


if __name__ == "__main__":
    main()
