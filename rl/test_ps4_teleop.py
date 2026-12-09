"""Check the PS4 controller path without a controller or a robot.

    .venv/bin/python test_ps4_teleop.py             # pad decoding + buttons, then sit / stand / e-stop in MuJoCo
    .venv/bin/python test_ps4_teleop.py --no-sim    # just the pad part (no MuJoCo needed)

1. Pad: fake Linux input events (the DS4's own codes and 0..255 ranges) go through a pipe into EvdevPad,
   and Teleop turns them into walker commands and modes.
2. Posture: the EGO walker in MuJoCo, driven the way ros_policy_node.py drives the real robot:
   walk, sit, stand up and walk again, stop, e-stop. He must not fall, must sit low and come back up.
"""

import argparse
import os
import pathlib
import struct
import sys
import tempfile

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import ps4_teleop as t  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parent


def ev(typ, code, value):
    return struct.pack("llHHi", 0, 0, typ, code, value)


def test_pad():
    d = tempfile.mkdtemp()
    fifo = os.path.join(d, "event0")
    os.mkfifo(fifo)
    w = os.open(fifo, os.O_RDWR | os.O_NONBLOCK)   # RDWR so opening it never blocks
    pad = t.EvdevPad(fifo)
    assert pad.open() and pad.ranges[0] == (0, 255)   # a FIFO has no EVIOCGABS: falls back to the DS4's range
    tele = t.Teleop()

    def step(*events):
        os.write(w, b"".join(ev(*e) for e in events))
        pressed = pad.poll()
        tele.buttons(pressed)
        return tele.command(pad)

    # stick full forward before X: nothing moves
    assert step((3, 1, 0)) == (0.0, 0.0, 0.0)
    cmd = step((1, 0x130, 1), (1, 0x130, 0))   # X pressed and released
    assert tele.driving and tele.mode == "walk"
    assert abs(cmd[0] - t.WALK_FWD) < 1e-6, cmd           # left stick up = forward at walking speed
    cmd = step((3, 5, 255))                                 # R2 squeezed all the way: run
    assert abs(cmd[0] - t.RUN_MAX) < 1e-6, cmd
    cmd = step((3, 5, 0), (3, 1, 255), (3, 0, 0), (3, 3, 0))  # stick back + left, right stick left
    assert abs(cmd[0] + t.WALK_BACK) < 1e-6 and abs(cmd[1] - t.SIDE) < 1e-2 and abs(cmd[2] - t.TURN) < 1e-2, cmd
    cmd = step((3, 1, 128), (3, 0, 128), (3, 3, 135))       # centred, right stick inside the dead zone
    assert cmd == (0.0, 0.0, 0.0), cmd
    step((1, 0x133, 1), (1, 0x133, 0))                       # triangle: sit
    assert tele.mode == "sit" and not tele.driving
    assert step((3, 1, 0)) == (0.0, 0.0, 0.0)               # sticks dead while sitting
    step((1, 0x13c, 1))                                     # PS: e-stop
    assert tele.mode == "estop"
    step((1, 0x13c, 0), (1, 0x131, 1), (1, 0x131, 0))       # O does not leave e-stop
    assert tele.mode == "estop"
    step((1, 0x130, 1), (1, 0x130, 0))                       # X does
    assert tele.mode == "walk" and tele.driving
    step((1, 0x131, 1), (1, 0x131, 0))                       # O: stop, sticks dead, still in walk mode
    assert tele.mode == "walk" and not tele.driving and tele.command(pad) == (0.0, 0.0, 0.0)
    os.close(w)
    os.unlink(fifo)

    # the device list parser: the pad, not its motion sensors or touchpad
    devices = pathlib.Path(d) / "devices"
    devices.write_text('I: Bus=0005\nN: Name="Wireless Controller Touchpad"\nH: Handlers=event9 mouse2\n\n'
                       'I: Bus=0005\nN: Name="Wireless Controller Motion Sensors"\nH: Handlers=event8\n\n'
                       'I: Bus=0005\nN: Name="Wireless Controller"\nH: Handlers=kbd event7 js0\n')
    real = pathlib.Path("/proc/bus/input/devices")
    orig = pathlib.Path.read_text
    pathlib.Path.read_text = lambda self, *a, **k: orig(devices if self == real else self, *a, **k)
    try:
        assert t.EvdevPad.find() == ("/dev/input/event7", "Wireless Controller")
    finally:
        pathlib.Path.read_text = orig
    print("pad: decoding, speeds, dead zone, X / O / triangle / PS logic, device search  OK")


def test_posture(policy, model):
    import mujoco
    import spec
    from policy import NumpyPolicy
    from posture import Posture

    m = mujoco.MjModel.from_xml_path(str(HERE / model))
    d = mujoco.MjData(m)
    pol = NumpyPolicy(str(HERE / policy))
    sub = round(spec.CONTROL_DT / m.opt.timestep)
    base = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    d.qpos[2], d.qpos[7:19] = 0.25, spec.STAND
    targets, last, phase, post = spec.STAND.copy(), np.zeros(12), 0.0, Posture()
    log = []

    def run(secs, cmd, mode=None):
        nonlocal targets, last, phase
        if mode:
            post.set_mode(mode, targets)
        cmd = np.asarray(cmd, float)
        x0 = d.qpos[:2].copy()
        for _ in range(int(secs / spec.CONTROL_DT)):
            held = post.override(cmd, targets)
            if held is not None:
                targets = held
            else:
                if post.take_restart():
                    phase, last = 0.0, np.zeros(12)
                g = spec.projected_gravity(d.qpos[3:7])
                obs = spec.observation(g, d.qvel[3:6], cmd, d.qpos[7:19], last, phase)
                phase = spec.advance_phase(phase, cmd)
                last = pol(obs)
                targets = spec.action_to_targets(last)
            d.ctrl[:] = targets
            for _ in range(sub):
                mujoco.mj_step(m, d)
        R = d.xmat[base].reshape(3, 3)
        out = dict(h=d.xpos[base][2], tilt=np.degrees(np.arccos(R[2, 2])),
                   moved=np.linalg.norm(d.qpos[:2] - x0), servo=np.abs(d.actuator_force).max())
        log.append(out)
        return out

    run(1.0, (0, 0, 0))
    h_stand = run(1.0, (0, 0, 0))["h"]
    walk = run(4.0, (0.2, 0, 0), "walk")
    sit = run(2.5, (0.2, 0, 0), "sit")              # sticks ignored while sitting
    up = run(2.5, (0, 0, 0), "walk")                # stand back up, hold
    again = run(4.0, (0.2, 0, 0))
    run(1.0, (0.2, 0, 0))
    frozen_at = targets.copy()
    est = run(2.0, (0.2, 0, 0), "estop")            # frozen mid-stride: targets must not change
    est_same = np.allclose(targets, frozen_at)
    back = run(3.0, (0.2, 0, 0), "walk")
    print(f"posture ({policy}): stand {h_stand:.3f} m | walk {walk['moved']:.2f} m in 4 s | "
          f"sit {sit['h']:.3f} m, moved {sit['moved']:.2f} m | up {up['h']:.3f} m | walk again {again['moved']:.2f} m | "
          f"e-stop moved {est['moved']:.2f} m, targets frozen {est_same} | after e-stop {back['moved']:.2f} m | "
          f"max tilt {max(l['tilt'] for l in log):.0f} deg, peak servo {max(l['servo'] for l in log):.2f} N.m")
    assert max(l["tilt"] for l in log) < 30, "fell over"
    assert walk["moved"] > 0.3 and again["moved"] > 0.3 and back["moved"] > 0.2, "didn't walk"
    assert sit["h"] < h_stand - 0.025, "didn't sit"
    assert sit["moved"] < 0.15, "walked while sitting"
    assert abs(up["h"] - h_stand) < 0.01, "didn't stand back up"
    assert est_same and est["moved"] < 0.15, "e-stop didn't freeze"


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--no-sim", action="store_true")
    a = p.parse_args()
    test_pad()
    if not a.no_sim:
        test_posture("policies/rocky_walk_ego.npz", "rocky_bob_ego.xml")
        test_posture("policies/rocky_walk.npz", "rocky_bob.xml")
    print("all OK")


if __name__ == "__main__":
    main()
