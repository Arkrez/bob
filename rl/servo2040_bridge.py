#!/usr/bin/env python3
"""Joint targets from ROS -> pulses on the Servo 2040, for all 12 of Rocky-Bob's servos.

    scripts/pi_run.sh python3 rl/servo2040_bridge.py                       # /dev/ttyACM0
    scripts/pi_run.sh python3 rl/servo2040_bridge.py --calib rl/servo_calib.json
    scripts/pi_run.sh python3 rl/servo2040_bridge.py --dry-run             # log the pulses instead of driving the board
    python3 rl/servo2040_bridge.py --write-calib rl/servo_calib.json       # a blank calibration file to fill in

Subscribes /leg_position_controller/commands (std_msgs/Float64MultiArray: 12 joint targets in rad, the
order ros_policy_node.py publishes: leg0 J1,J3,J4, leg1, leg2, leg3) and writes "P us1 ... us12" lines to
firmware/servo2040/main.py 50 times a second. Publishes /joint_states with the angles it has sent (the
servos can't report theirs), and /servo_status (std_msgs/String, the board's "V=... I=..." line) every 2 s.

Legs to channels. Sim legs: leg0 rear-right, leg1 rear-left, leg2 front-left, leg3 front-right (from the
leg mounts in rocky_bob.xml). Servo 2040 as wired on the assembled robot (checked by moving each servo, Dec
2026): SERVO 1-3 front-left, 4-6 front-right, 7-9 rear-left, 10-12 rear-right, each hip yaw, hip pitch, knee.
A calibration file's "servos" list (SERVO number per policy joint) overrides this.

Angle to pulse, as leg_mirror.py and servo_ui.py: 0 rad = 1500 us (leg straight out and level), 1000 us per
90 degrees. Joint angles follow the sim: yaw positive counter-clockwise seen from above, hip pitch and knee
positive swing the leg down. Each servo has a direction (+1/-1: one mounted the other way round turns
backwards) and a trim (degrees of joint angle: the spline only goes on in 14.4 degree steps). They come
from a calibration file (--calib, see write_calib below), default all +1 and 0.

Safety:
- targets are clamped to the policy's limit (+/-81 degrees) and the firmware's 600..2400 us;
- every servo moves at most MAX_RATE rad/s, so a jump (a reset, a bad message) can't snap a leg;
- the first move after start-up (the board centres every servo at power-up, legs straight out) and the first
  after a pause of over 1 s go at START_RATE, slowly;
- with no command for 0.5 s it stops writing, and the servos hold their last pulse (the firmware never goes limp).
"""

import argparse
import json
import math
import pathlib
import sys
import time

TARGET_LIMIT = 0.9 * math.pi / 2   # rad, as spec.TARGET_LIMIT
US_PER_RAD = 1000 / (math.pi / 2)
PULSE_MIN, PULSE_MAX = 600, 2400
MAX_RATE = 8.0      # rad/s: the servo's own free speed, so a walking gait isn't slowed, only jumps are
START_RATE = 0.8    # rad/s for the first move, and after a pause
RATE_HZ = 50
STALE = 0.5         # s without a command before it stops writing
# channel (0-based) for each joint in policy order: leg0 (RR) -> SERVO 10-12, leg1 (RL) -> 7-9,
# leg2 (FL) -> 1-3, leg3 (FR) -> 4-6
CHANNEL = [3 * first + j for first in (3, 2, 0, 1) for j in range(3)]
LEG_NAMES = ["rear-right", "rear-left", "front-left", "front-right"]
JOINT_NAMES = ["hip yaw", "hip pitch", "knee"]


def load_calib(path):
    """{"signs": [12 x +1/-1], "trims_deg": [12 floats], "servos": [12 SERVO numbers 1-12]}, all in policy
    joint order. Missing: all +1, 0 and the CHANNEL wiring. A "servos" list replaces CHANNEL (module-wide)."""
    global CHANNEL
    signs, trims = [1.0] * 12, [0.0] * 12
    if path:
        c = json.loads(pathlib.Path(path).read_text())
        signs = [float(s) for s in c.get("signs", signs)]
        trims = [float(t) for t in c.get("trims_deg", trims)]
        if len(signs) != 12 or len(trims) != 12 or any(s not in (1.0, -1.0) for s in signs):
            raise ValueError(f"{path}: need 12 signs (+1/-1) and 12 trims_deg")
        if "servos" in c:
            ch = [int(n) - 1 for n in c["servos"]]
            if sorted(ch) != list(range(12)):
                raise ValueError(f"{path}: servos must be SERVO 1-12, each once")
            CHANNEL = ch
    return signs, [math.radians(t) for t in trims]


def write_calib(path):
    """Write a calibration file to edit by hand, with a note of which servo each entry is."""
    note = [f"{i}: {LEG_NAMES[i // 3]} {JOINT_NAMES[i % 3]} = SERVO {CHANNEL[i] + 1}" for i in range(12)]
    pathlib.Path(path).write_text(json.dumps({"order": note, "servos": [c + 1 for c in CHANNEL], "signs": [1] * 12,
                                              "trims_deg": [0] * 12}, indent=2) + "\n")


def pulses(angles, signs, trims):
    """Joint angles (rad, policy order) -> 12 pulse widths (us) in Servo 2040 channel order."""
    out = [1500.0] * 12
    for i, a in enumerate(angles):
        a = max(-TARGET_LIMIT, min(TARGET_LIMIT, a))
        us = 1500 + signs[i] * (a + trims[i]) * US_PER_RAD
        out[CHANNEL[i]] = max(PULSE_MIN, min(PULSE_MAX, us))
    return out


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
    ap.add_argument("--serial", default="/dev/ttyACM0")
    ap.add_argument("--calib", help="calibration file: signs and trims (see --write-calib)")
    ap.add_argument("--write-calib", metavar="PATH", help="write a blank calibration file to edit, then exit")
    ap.add_argument("--dry-run", action="store_true", help="print the pulses instead of writing to the board")
    a, ros_args = ap.parse_known_args()
    if a.write_calib:
        write_calib(a.write_calib)
        print(f"wrote {a.write_calib}: set a servo's sign to -1 if it turns the wrong way, trims in degrees")
        return
    signs, trims = load_calib(a.calib)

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
            self.get_logger().info(f"driving {'(dry run)' if board is None else a.serial}; signs {signs}, "
                                   f"trims {[round(math.degrees(t), 1) for t in trims]} deg")

        def on_cmd(self, msg):
            if not self.slew.command(list(msg.data), time.monotonic()):
                self.rejected += 1
                if self.rejected % 50 == 1:
                    self.get_logger().error(f"rejected a command: need 12 finite angles, got {len(msg.data)}")

        def tick(self):
            pos = self.slew.step(time.monotonic())
            if pos is None:
                return
            us = pulses(pos, signs, trims)
            line = "P " + " ".join(f"{u:.0f}" for u in us) + "\n"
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
