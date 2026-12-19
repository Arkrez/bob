"""Check the robot-side I/O without the robot: imu_node.py's maths and servo2040_bridge.py's mapping.

    .venv/bin/python test_robot_io.py

- IMU: a sensor mounted turned (any of the 24 right-angle mountings) still gives the body's orientation
  and turn rates; the --print check list in imu_node.py has the right signs.
- Servo bridge: joints land on the right Servo 2040 channels, angle -> pulse matches leg_mirror.py and
  servo_ui.py (1500 us at 0, 1000 us per 90 deg), signs and trims apply, limits hold, the slew is gentle
  at first, fast after, and goes quiet when commands stop.
"""

import itertools
import json
import math
import pathlib
import sys
import tempfile

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import imu_node as imu  # noqa: E402
import servo2040_bridge as sb  # noqa: E402
import servo_map  # noqa: E402
import spec  # noqa: E402


def rand_quat(rng):
    q = rng.normal(size=4)
    return q / np.linalg.norm(q)


def test_imu():
    rng = np.random.default_rng(0)
    n = 0
    for perm in itertools.permutations("xyz"):
        for signs in itertools.product("+-", repeat=3):
            mount = ",".join(s + a for s, a in zip(signs, perm))
            try:
                M = imu.mount_matrix(mount)
            except ValueError:
                continue   # mirror images are refused
            n += 1
            for _ in range(20):
                q_b = rand_quat(rng)
                R_wb = imu.quat_to_matrix(*q_b)
                w_b = rng.normal(size=3)
                R_ws = R_wb @ M            # sensor axes in the world: body = M @ sensor
                q_s = imu.matrix_to_quat(R_ws)
                q, w = imu.to_body(q_s, M.T @ w_b, M)
                assert np.allclose(imu.quat_to_matrix(*q), R_wb, atol=1e-9), mount
                assert np.allclose(w, w_b), mount
    assert n == 24, n
    for bad in ("x,x,z", "-x,y,z", "x,y"):
        try:
            imu.mount_matrix(bad)
            raise AssertionError(bad)
        except ValueError:
            pass

    def g(axis, deg):   # gravity in the body frame after turning the body about a world axis
        h = math.radians(deg) / 2
        q = np.r_[math.cos(h), math.sin(h) * np.asarray(axis, float)]
        return spec.projected_gravity(q)
    assert np.allclose(g((1, 0, 0), 0), (0, 0, -1))
    assert g((0, 1, 0), 20)[0] > 0.3        # rotating about +y by + tips the nose (x) down
    assert g((1, 0, 0), -20)[1] > 0.3       # rotating about +x by - drops the left side (y)
    print(f"imu: all {n} right-angle mountings recover orientation and gyro; --print signs  OK")


def test_bridge():
    m = servo_map.ServoMap()                 # rl/servo_calib.json as committed
    # policy legs: leg0 rear-right, leg1 rear-left, leg2 front-left, leg3 front-right
    pin = {name: p for name, p in zip(m.names, m.pins)}
    pol = [m.names[k] for k in m.policy]
    assert pol[:3] == ["rear-right yaw", "rear-right hip", "rear-right knee"] and pol[9] == "front-right yaw"
    a = [0.0] * 12
    a[9] = math.pi / 4                      # leg3 (front-right) yaw +45 deg
    us = m.policy_pulses(a)
    fr = pin["front-right yaw"] - 1
    assert len(us) == servo_map.PINS and abs(us[fr] - 2000) < 1e-6 and all(u == 1500 for k, u in enumerate(us) if k != fr)
    a[9] = 3.0                              # past the limit: clamped to 81 deg
    assert abs(m.policy_pulses(a)[fr] - (1500 + 81 * 1000 / 90)) < 0.5
    k = m.policy[9]
    m.signs[k], m.trims[k] = -1.0, 3.6
    a[9] = math.radians(10)
    assert abs(m.policy_pulses(a)[fr] - (1500 - 13.6 * 1000 / 90)) < 1e-6
    d = tempfile.mkdtemp()
    bad = json.loads(servo_map.DEFAULT.read_text())
    bad["rear-left"]["pins"] = [1, 8, 9]    # pin 1 twice
    pathlib.Path(f"{d}/c.json").write_text(json.dumps(bad))
    try:
        servo_map.ServoMap(f"{d}/c.json")
        raise AssertionError("duplicate pin accepted")
    except ValueError:
        pass

    sl = sb.Slew()
    assert sl.step(0.0) is None                        # nothing until a command
    assert not sl.command([0.0] * 11, 0.0)             # wrong length refused
    assert not sl.command([float("nan")] * 12, 0.0)
    assert sl.command(list(spec.STAND), 0.0)
    t, steps = 0.0, 0
    while True:                                        # first move to STAND: gentle
        t += 1 / sb.RATE_HZ
        sl.command(list(spec.STAND), t)
        steps += 1
        if np.allclose(sl.step(t), spec.STAND):
            break
    secs = steps / sb.RATE_HZ
    assert abs(secs - 1.05 / sb.START_RATE) < 0.05, secs
    jump = list(spec.STAND)
    jump[2] = -1.0                                     # a 2 rad jump on one knee, now at walking rate
    sl.command(jump, t + 0.02)
    p = sl.step(t + 0.02)
    assert abs(p[2] - (1.05 - sb.MAX_RATE / sb.RATE_HZ)) < 1e-9
    assert sl.step(t + 0.02 + sb.STALE + 0.01) is None  # stale: stops writing
    sl.command(jump, t + 5.0)                          # after a pause: gentle again
    p2 = sl.step(t + 5.0)
    assert abs(p2[2] - (p[2] - sb.START_RATE / sb.RATE_HZ)) < 1e-9
    print(f"servo bridge: pin map, pulses, signs/trims, limits, calib file, slew (stand-up {secs:.1f} s)  OK")


if __name__ == "__main__":
    test_imu()
    test_bridge()
    print("all OK")
