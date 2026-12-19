#!/usr/bin/env python3
"""Joint targets from ROS -> pulses on the Servo 2040, for all 12 of Rocky-Bob's servos.

    scripts/pi_run.sh python3 rl/servo2040_bridge.py                       # the Servo 2040 on USB
    scripts/pi_run.sh python3 rl/servo2040_bridge.py --dry-run             # log the pulses instead of driving the board

Subscribes /leg_position_controller/commands (std_msgs/Float64MultiArray: 12 joint targets in rad, the
order ros_policy_node.py publishes: leg0 J1,J3,J4, leg1, leg2, leg3) and writes "P us1 ... us12" lines to
firmware/servo2040/main.py 50 times a second. Publishes /joint_states with the angles it has sent (the
servos can't report theirs), and /servo_status (std_msgs/String, the board's "V=... I=..." line) every 2 s.

Which pin each joint is on, its direction and its trim: rl/servo_calib.json, read by rl/servo_map.py (the same
file the slider page servo_ui.py uses). Joint angles follow the sim: 0 = leg straight out and level, yaw positive
counter-clockwise seen from above, hip pitch and knee positive swing the leg down.

Safety:
- targets are clamped to the policy's limit (+/-81 degrees) and the firmware's 600..2400 us;
- every servo moves at most MAX_RATE rad/s, so a jump (a reset, a bad message) can't snap a leg;
- the first move after start-up (the board centres every servo at power-up, legs straight out) and the first
  after a pause of over 1 s go at START_RATE, slowly;
- with no command for 0.5 s it stops writing, and the servos hold their last pulse (the firmware never goes limp).
"""

import argparse
import glob
import math
import pathlib
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import servo_map  # noqa: E402

TARGET_LIMIT = 0.9 * math.pi / 2   # rad, as spec.TARGET_LIMIT
MAX_RATE = 8.0      # rad/s: the servo's own free speed, so a walking gait isn't slowed, only jumps are
START_RATE = 0.8    # rad/s for the first move, and after a pause
RATE_HZ = 50
STALE = 0.5         # s without a command before it stops writing


class Slew:
    """The angles actually sent: they follow the targets at a limited rate."""

    def __init__(self):
        self.pos = [0.0] * 12      # the board centres every servo at power-up
        self.target = None
        self.last_cmd = -1e9
        self.gentle = True         # first move: slowly

    def command(self, targets, now):
        if len(targets) != 12 or not all(math.isfinite(t) for t in targets):
            return False
        if now - self.last_cmd > 1.0:
            self.gentle = True
        self.target = [max(-TARGET_LIMIT, min(TARGET_LIMIT, float(t))) for t in targets]
        self.last_cmd = now
        return True

    def step(self, now, dt=1 / RATE_HZ):
        """New angles to send, or None to send nothing (no command yet, or stale)."""
        if self.target is None or now - self.last_cmd > STALE:
            return None
        rate = START_RATE if self.gentle else MAX_RATE
        s = rate * dt
        self.pos = [p + max(-s, min(s, t - p)) for p, t in zip(self.pos, self.target)]
        if self.gentle and all(abs(p - t) < 1e-3 for p, t in zip(self.pos, self.target)):
            self.gentle = False
        return self.pos


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--serial", default=(glob.glob("/dev/serial/by-id/*MicroPython*") or ["/dev/ttyACM0"])[0])
    ap.add_argument("--calib", default=str(servo_map.DEFAULT), help="pins, signs and trims (rl/servo_calib.json)")
    ap.add_argument("--dry-run", action="store_true", help="print the pulses instead of writing to the board")
    a, ros_args = ap.parse_known_args()
    smap = servo_map.ServoMap(a.calib)

    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray, String

    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
    from spec import JOINT_NAMES as SIM_JOINTS

    board = None
    if not a.dry_run:
        import serial
        board = serial.Serial(a.serial, 115200, timeout=0.05)
        board.reset_input_buffer()

    class Bridge(Node):
        def __init__(self):
            super().__init__("servo2040_bridge")
            self.slew = Slew()
            self.create_subscription(Float64MultiArray, "/leg_position_controller/commands", self.on_cmd, 10)
            self.joints = self.create_publisher(JointState, "/joint_states", 10)
            self.status = self.create_publisher(String, "/servo_status", 10)
            self.create_timer(1 / RATE_HZ, self.tick)
            self.create_timer(2.0, self.ask_status)
            self.rejected = 0
            self.get_logger().info(f"driving {'(dry run)' if board is None else a.serial}; pins {smap.pins}, "
                                   f"signs {smap.signs}, trims {smap.trims} deg (page order, {a.calib})")

        def on_cmd(self, msg):
            if not self.slew.command(list(msg.data), time.monotonic()):
                self.rejected += 1
                if self.rejected % 50 == 1:
                    self.get_logger().error(f"rejected a command: need 12 finite angles, got {len(msg.data)}")

        def tick(self):
            pos = self.slew.step(time.monotonic())
            if pos is None:
                return
            line = servo_map.line(smap.policy_pulses(pos))
            if board is None:
                self.get_logger().info(line.strip(), throttle_duration_sec=1.0)
            else:
                board.write(line.encode())
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name, js.position = list(SIM_JOINTS), list(pos)
            self.joints.publish(js)

        def ask_status(self):
            if board is None:
                return
            reply = board.read(board.in_waiting or 0).decode(errors="replace")   # anything the board said
            for line in reply.splitlines():
                if line.startswith("bob-servo2040"):
                    self.status.publish(String(data=line.strip()))
                elif line.strip():
                    self.get_logger().warn(f"board: {line.strip()}")
            board.write(b"?\n")   # the reply is read on the next call

    rclpy.init(args=ros_args)
    node = Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
