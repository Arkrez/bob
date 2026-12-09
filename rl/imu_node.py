#!/usr/bin/env python3
"""BNO085 IMU -> /imu (sensor_msgs/Imu), for the walking policy on the real robot.

    scripts/pi_run.sh python3 rl/imu_node.py                  # I2C bus 1, address 0x4A
    scripts/pi_run.sh python3 rl/imu_node.py --address 0x4B   # boards with the address jumper (or DI pin) set
    scripts/pi_run.sh python3 rl/imu_node.py --print          # print tilt and gyro, no ROS (to check the mounting)

The walker needs two things from it (spec.observation): which way gravity points in the body frame,
from the orientation, and the body's turn rates. It uses the BNO085's game rotation vector: roll and pitch
are held to gravity, heading is gyro-only (it drifts, which the walker doesn't care about) and ignores
the magnetometer, which the servo currents and the battery would upset anyway. Published at 100 Hz,
twice the walker's rate.

Body frame: x forward, y left, z up, as in the sim (MuJoCo's imu site, Webots' inertial unit). The CAD
puts the IMU flat on its shelf with its x forward, so the default needs no change. If it's mounted turned,
say where each of the sensor's axes points with --mount: "x,y,z" (default) means sensor x is body x and so
on; "-y,x,z" means sensor x points body -y (right) and sensor y points body x (forward). Check with
--print, which shows gravity in the body frame and the gyro:
    level                      gravity  0.00  0.00 -1.00
    nose tipped down           gravity x goes positive
    left side tipped down      gravity y goes positive
    turned left (from above)   gyro z positive while turning

Needs (in the bob-robot container, Dockerfile.robot installs them): adafruit-circuitpython-bno08x,
adafruit-extended-bus. I2C must be on (raspi-config, or dtparam=i2c_arm=on in /boot/firmware/config.txt).
"""

import argparse
import math
import sys
import time

import numpy as np

RATE_HZ = 100.0
AXES = {"x": 0, "y": 1, "z": 2}


def mount_matrix(spec):
    """'x,y,z'-style mounting -> M with body = M @ sensor. Each entry says where that sensor axis points."""
    parts = [p.strip().lower() for p in spec.split(",")]
    if len(parts) != 3:
        raise ValueError("--mount needs three axes, like x,y,z or -y,x,z")
    M = np.zeros((3, 3))
    for col, p in enumerate(parts):
        sign = -1.0 if p.startswith("-") else 1.0
        axis = p.lstrip("+-")
        if axis not in AXES:
            raise ValueError(f"--mount: '{p}' is not an axis")
        M[AXES[axis], col] = sign
    if abs(np.linalg.det(M) - 1.0) > 1e-9:
        raise ValueError(f"--mount {spec}: not a rotation (a mirror image, or an axis used twice)")
    return M


def quat_to_matrix(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def matrix_to_quat(R):
    """Rotation matrix -> unit quaternion (w, x, y, z), w >= 0."""
    t = np.trace(R)
    if t > 0:
        s = 2 * math.sqrt(t + 1)
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * math.sqrt(1 + R[i, i] - R[j, j] - R[k, k])
        q = [0.0] * 4
        q[0] = (R[k, j] - R[j, k]) / s
        q[1 + i] = 0.25 * s
        q[1 + j] = (R[j, i] + R[i, j]) / s
        q[1 + k] = (R[k, i] + R[i, k]) / s
    q = np.array(q)
    q /= np.linalg.norm(q)
    return q if q[0] >= 0 else -q


def to_body(quat_wxyz, gyro, M):
    """Sensor orientation (world <- sensor) and sensor-frame gyro -> body orientation (world <- body), body gyro."""
    R_ws = quat_to_matrix(*quat_wxyz)
    R_wb = R_ws @ M.T          # body vector v_b is M.T @ v_b in sensor axes
    return matrix_to_quat(R_wb), M @ np.asarray(gyro, float)


class Bno085:
    def __init__(self, bus, address):
        from adafruit_bno08x import BNO_REPORT_GAME_ROTATION_VECTOR, BNO_REPORT_GYROSCOPE
        from adafruit_bno08x.i2c import BNO08X_I2C
        from adafruit_extended_bus import ExtendedI2C
        self.dev = BNO08X_I2C(ExtendedI2C(bus), address=address)
        interval = int(1e6 / RATE_HZ)   # us
        self.dev.enable_feature(BNO_REPORT_GAME_ROTATION_VECTOR, interval)
        self.dev.enable_feature(BNO_REPORT_GYROSCOPE, interval)

    def read(self):
        i, j, k, real = self.dev.game_quaternion
        return (real, i, j, k), self.dev.gyro


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--bus", type=int, default=1, help="I2C bus (/dev/i2c-N); the Pi's GPIO pins 3 and 5 are bus 1")
    p.add_argument("--address", type=lambda s: int(s, 0), default=0x4A)
    p.add_argument("--mount", default="x,y,z", help="where the sensor's x,y,z axes point in the body frame")
    p.add_argument("--print", action="store_true", help="print instead of publishing (no ROS)")
    a, ros_args = p.parse_known_args()
    M = mount_matrix(a.mount)

    def connect():
        while True:
            try:
                imu = Bno085(a.bus, a.address)
                print(f"BNO085 on /dev/i2c-{a.bus} at {a.address:#04x}, mount {a.mount}", flush=True)
                return imu
            except Exception as e:   # not wired, wrong address, still booting: keep trying
                print(f"BNO085 not found ({e}); retrying in 2 s", flush=True)
                time.sleep(2)

    pub = node = None
    if not a.print:
        import rclpy
        from sensor_msgs.msg import Imu
        rclpy.init(args=ros_args)
        node = rclpy.create_node("bno085_imu")
        pub = node.create_publisher(Imu, "/imu", 10)

    sys.path.insert(0, __file__.rsplit("/", 1)[0])
    from spec import projected_gravity

    imu, errors, nxt, last_print = connect(), 0, time.monotonic(), 0.0
    while True:
        try:
            q_s, g_s = imu.read()
            errors = 0
        except Exception as e:   # the BNO08x over I2C drops a packet now and then
            errors += 1
            if errors >= 20:
                print(f"BNO085 stopped answering ({e}): reconnecting", flush=True)
                imu = connect()
                errors = 0
            continue
        q, gyro = to_body(q_s, g_s, M)
        if a.print:
            if time.monotonic() - last_print > 0.2:
                last_print = time.monotonic()
                g = projected_gravity(q)
                print(f"gravity (body) {g[0]:+.2f} {g[1]:+.2f} {g[2]:+.2f}   gyro {gyro[0]:+.2f} {gyro[1]:+.2f} {gyro[2]:+.2f} rad/s",
                      flush=True)
        else:
            m = Imu()
            m.header.stamp = node.get_clock().now().to_msg()
            m.header.frame_id = "base_link"
            m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z = (float(v) for v in q)
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = (float(v) for v in gyro)
            m.linear_acceleration_covariance[0] = -1.0   # no acceleration published
            pub.publish(m)
        nxt += 1 / RATE_HZ
        time.sleep(max(0.0, nxt - time.monotonic()))
        if time.monotonic() - nxt > 1.0:
            nxt = time.monotonic()


if __name__ == "__main__":
    main()
