#!/usr/bin/env python3
"""Drive Bob with a PS4 DualShock 4 (or PS5 DualSense) controller.

    python3 rl/ps4_teleop.py                      # on the Pi: pad over Bluetooth -> /cmd_vel + /bob_mode
    python3 rl/ps4_teleop.py --udp HOST:8767      # on a computer without ROS: send to a relay instead
    python3 rl/ps4_teleop.py --relay              # beside ROS (e.g. in the sim container): UDP -> ROS
    python3 rl/ps4_teleop.py --test               # just print what the pad is doing (no ROS, no robot)

Controls (nothing moves until you press X once):
    left stick        walk forward / back, and sidestep left / right
    right stick       turn left / right (left-right only)
    R2 (squeeze)      run: raises the forward top speed from walking to --run-max
    X  (cross)        stand up and walk (also: start, and leave sit or e-stop)
    O  (circle)       stop: stand still, ignore the sticks until X
    triangle          sit down (a low crouch), stand up again with X
    PS button         E-STOP: freeze every joint where it is; only X (stand) or triangle (sit) leave it
    options           print the current state

Messages: /cmd_vel (geometry_msgs/Twist: linear.x, linear.y m/s, angular.z rad/s) at 20 Hz while the
sticks are in use, then for 0.3 s of zeros after they're let go, then nothing, so a navigator or another
/cmd_vel source can drive when the pad is idle. ros_policy_node.py and the Webots bridge stand him still 1 s
after the last /cmd_vel, so a dead pad or a crashed script stops him. /bob_mode (std_msgs/String: walk,
sit, estop) on each button press and twice a second after that (rl/posture.py acts on it).

Reading the pad: on Linux straight from the kernel's input device (/dev/input/event*, no extra packages,
works inside the bob-robot container). Elsewhere (macOS, Windows) through pygame (pip install pygame).
Speeds default to what the walkers were trained on (rl/env.py COMMAND_MIX).
"""

import argparse
import errno
import json
import math
import os
import pathlib
import select
import socket
import struct
import sys
import time

WALK_FWD = 0.18     # m/s forward at full stick (env.py trains walking up to 0.18)
WALK_BACK = 0.12    # m/s backward
SIDE = 0.10         # m/s sidestep
TURN = 1.0          # rad/s
RUN_MAX = 0.35      # m/s forward with R2 fully squeezed (the EGO champion manages ~0.3)
DEADZONE = 0.15
RATE = 20.0         # Hz
TAIL = 0.3          # s of zero commands after the sticks are let go
UDP_PORT = 8767


def shape(v, dead=DEADZONE):
    """Stick value -1..1 -> -1..1 with a dead zone round the centre and a gentle curve (fine control near 0)."""
    if abs(v) < dead:
        return 0.0
    x = (abs(v) - dead) / (1 - dead)
    return math.copysign(min(1.0, 0.4 * x + 0.6 * x * x), v)


class Pad:
    """State of the pad, normalised: sticks -1..1 (right and down positive, as reported), triggers 0..1."""
    BUTTONS = ("cross", "circle", "triangle", "square", "ps", "options", "share", "l1", "r1")

    def __init__(self):
        self.lx = self.ly = self.rx = self.ry = 0.0
        self.l2 = self.r2 = 0.0
        self.down = set()
        self.connected = False
        self.name = ""

    def poll(self):
        """Read what has changed. Returns the buttons pressed since the last poll."""
        raise NotImplementedError


class EvdevPad(Pad):
    """Linux input events, read directly (struct input_event), so it needs nothing installed."""
    EV_KEY, EV_ABS = 1, 3
    KEYS = {0x130: "cross", 0x131: "circle", 0x133: "triangle", 0x134: "square", 0x13c: "ps",
            0x13b: "options", 0x13a: "share", 0x136: "l1", 0x137: "r1"}
    AXES = {0: "lx", 1: "ly", 3: "rx", 4: "ry", 2: "l2", 5: "r2"}
    EVENT = struct.Struct("llHHi")

    def __init__(self, device=None):
        super().__init__()
        self.device, self.fd, self.ranges, self.next_scan = device, None, {}, 0.0

    @staticmethod
    def find():
        """The pad's event device from /proc/bus/input/devices (not its motion-sensor or touchpad siblings)."""
        try:
            text = pathlib.Path("/proc/bus/input/devices").read_text()
        except OSError:
            return None, ""
        for block in text.split("\n\n"):
            name = next((l.split("=", 1)[1].strip('"') for l in block.splitlines() if l.startswith("N: Name=")), "")
            if not any(k in name for k in ("Wireless Controller", "DualSense", "DualShock")):
                continue
            if "Motion" in name or "Touchpad" in name:
                continue
            for l in block.splitlines():
                if l.startswith("H: Handlers="):
                    ev = next((h for h in l.split("=", 1)[1].split() if h.startswith("event")), None)
                    if ev:
                        return f"/dev/input/{ev}", name
        return None, ""

    def absinfo(self, code):
        """(min, max) of an axis, from the EVIOCGABS ioctl; DS4 sticks and triggers are 0..255."""
        try:
            import fcntl
            buf = bytearray(24)
            fcntl.ioctl(self.fd, (2 << 30) | (24 << 16) | (ord("E") << 8) | (0x40 + code), buf)
            _, lo, hi = struct.unpack("iii", bytes(buf[:12]))
            if hi > lo:
                return lo, hi
        except OSError:
            pass
        return 0, 255

    def open(self):
        path, name = (self.device, self.device) if self.device else self.find()
        if not path:
            return False
        try:
            self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        except OSError as e:
            if e.errno == errno.EACCES:
                print(f"no permission to read {path}: run with sudo, or add yourself to the 'input' group",
                      file=sys.stderr)
            return False
        self.ranges = {c: self.absinfo(c) for c in self.AXES}
        self.connected, self.name = True, name
        print(f"controller connected: {name} ({path})", flush=True)
        return True

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
        self.fd, self.connected = None, False
        self.lx = self.ly = self.rx = self.ry = self.l2 = self.r2 = 0.0
        self.down.clear()
        print("controller disconnected: stopping", flush=True)

    def poll(self):
        pressed = set()
        if self.fd is None:
            if time.monotonic() >= self.next_scan:
                self.next_scan = time.monotonic() + 1.0
                self.open()
            return pressed
        try:
            while select.select([self.fd], [], [], 0)[0]:
                data = os.read(self.fd, self.EVENT.size * 64)
                if not data:
                    raise OSError(errno.ENODEV, "gone")
                for i in range(0, len(data) - self.EVENT.size + 1, self.EVENT.size):
                    _, _, typ, code, value = self.EVENT.unpack_from(data, i)
                    if typ == self.EV_KEY and code in self.KEYS:
                        b = self.KEYS[code]
                        if value:
                            if b not in self.down:
                                pressed.add(b)
                            self.down.add(b)
                        else:
                            self.down.discard(b)
                    elif typ == self.EV_ABS and code in self.AXES:
                        lo, hi = self.ranges[code]
                        u = (value - lo) / (hi - lo)
                        name = self.AXES[code]
                        setattr(self, name, u if name in ("l2", "r2") else 2 * u - 1)
        except OSError:
            self.close()
        return pressed


class PygamePad(Pad):
    """SDL's game-controller layer through pygame: the same button names on macOS, Windows and Linux."""

    def __init__(self):
        super().__init__()
        os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")   # read it with no window focused
        os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
        os.environ.setdefault("SDL_NO_SIGNAL_HANDLERS", "1")   # else SDL swallows Ctrl-C
        try:
            import pygame
            from pygame._sdl2 import controller
        except ImportError:
            sys.exit("reading the pad here needs pygame:  pip install pygame")
        self.pg, self.ctl = pygame, controller
        pygame.display.init()   # the event pump needs it; no window is opened
        controller.init()
        self.pad, self.next_scan = None, 0.0
        c = pygame   # the CONTROLLER_* constants live at the top level
        self.map = {c.CONTROLLER_BUTTON_A: "cross", c.CONTROLLER_BUTTON_B: "circle",
                    c.CONTROLLER_BUTTON_Y: "triangle", c.CONTROLLER_BUTTON_X: "square",
                    c.CONTROLLER_BUTTON_GUIDE: "ps", c.CONTROLLER_BUTTON_START: "options",
                    c.CONTROLLER_BUTTON_BACK: "share", c.CONTROLLER_BUTTON_LEFTSHOULDER: "l1",
                    c.CONTROLLER_BUTTON_RIGHTSHOULDER: "r1"}

    def poll(self):
        pg, c = self.pg, self.pg
        pg.event.pump()
        pressed = set()
        if self.pad is not None and not self.pad.attached():
            self.pad, self.connected = None, False
            self.lx = self.ly = self.rx = self.ry = self.l2 = self.r2 = 0.0
            self.down.clear()
            print("controller disconnected: stopping", flush=True)
        if self.pad is None:
            if time.monotonic() < self.next_scan:
                return pressed
            self.next_scan = time.monotonic() + 1.0
            for i in range(self.ctl.get_count()):
                if self.ctl.is_controller(i):
                    self.pad = self.ctl.Controller(i)
                    self.connected, self.name = True, self.pad.name
                    print(f"controller connected: {self.name}", flush=True)
                    break
            if self.pad is None:
                return pressed
        axis = lambda a: self.pad.get_axis(a) / 32767.0   # noqa: E731
        self.lx, self.ly = axis(c.CONTROLLER_AXIS_LEFTX), axis(c.CONTROLLER_AXIS_LEFTY)
        self.rx, self.ry = axis(c.CONTROLLER_AXIS_RIGHTX), axis(c.CONTROLLER_AXIS_RIGHTY)
        self.l2, self.r2 = axis(c.CONTROLLER_AXIS_TRIGGERLEFT), axis(c.CONTROLLER_AXIS_TRIGGERRIGHT)
        down = {name for b, name in self.map.items() if self.pad.get_button(b)}
        pressed = down - self.down
        self.down = down
        return pressed


class Teleop:
    """Buttons and sticks -> walker command and mode. Pure logic, so it can be tested without a pad."""

    def __init__(self, run_max=RUN_MAX, scale=1.0):
        self.run_max, self.scale = run_max, scale
        self.driving = False          # sticks do nothing until X
        self.mode = None              # last mode asked for (None: never asked; the robot keeps its own)
        self.mode_changed = False

    def buttons(self, pressed):
        if "ps" in pressed:
            self.ask("estop")
            self.driving = False
            print("E-STOP: frozen. X stands him up, triangle sits him down", flush=True)
        elif "triangle" in pressed:
            self.ask("sit")
            self.driving = False
            print("sit", flush=True)
        elif "cross" in pressed:
            self.ask("walk")
            self.driving = True
            print("walk: sticks live", flush=True)
        elif "circle" in pressed:
            self.driving = False
            print("stop: standing still (X to drive again)", flush=True)

    def ask(self, mode):
        self.mode_changed = mode != self.mode
        self.mode = mode

    def command(self, pad):
        """(vx, vy, wz) for the sticks right now; zeros unless driving."""
        if not (self.driving and pad.connected):
            return (0.0, 0.0, 0.0)
        fwd = -shape(pad.ly)
        top = WALK_FWD + max(0.0, min(1.0, pad.r2)) * max(0.0, self.run_max - WALK_FWD)
        vx = fwd * (top if fwd > 0 else WALK_BACK)
        vy = -shape(pad.lx) * SIDE
        wz = -shape(pad.rx) * TURN
        return (vx * self.scale, vy * self.scale, wz * self.scale)


class RosOut:
    def __init__(self):
        import rclpy
        from geometry_msgs.msg import Twist
        from std_msgs.msg import String
        rclpy.init()
        self.rclpy, self.Twist, self.String = rclpy, Twist, String
        self.node = rclpy.create_node("bob_ps4_teleop")
        self.cmd = self.node.create_publisher(Twist, "/cmd_vel", 10)
        self.mode = self.node.create_publisher(String, "/bob_mode", 10)

    def send(self, cmd, mode):
        if cmd is not None:
            t = self.Twist()
            t.linear.x, t.linear.y, t.angular.z = (float(v) for v in cmd)
            self.cmd.publish(t)
        if mode is not None:
            self.mode.publish(self.String(data=mode))
        self.rclpy.spin_once(self.node, timeout_sec=0)


class UdpOut:
    def __init__(self, target):
        host, _, port = target.rpartition(":") if ":" in target else (target, "", UDP_PORT)
        self.addr = (host or target, int(port or UDP_PORT))
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, cmd, mode):
        msg = {}
        if cmd is not None:
            msg["cmd"] = [round(float(v), 4) for v in cmd]
        if mode is not None:
            msg["mode"] = mode
        if msg:
            try:
                self.sock.sendto(json.dumps(msg).encode(), self.addr)
            except OSError:
                pass   # relay not up yet: the next packet tries again


class PrintOut:
    def __init__(self):
        self.last = None

    def send(self, cmd, mode):
        line = (f"cmd vx {cmd[0]:+.2f} vy {cmd[1]:+.2f} wz {cmd[2]:+.2f}" if cmd is not None else "cmd --") + \
               (f"   mode {mode}" if mode else "")
        if line != self.last:
            print(line, flush=True)
            self.last = line


def relay(port):
    """UDP packets from ps4_teleop.py --udp -> /cmd_vel and /bob_mode (run this where ROS is)."""
    out = RosOut()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", port))
    sock.settimeout(0.05)
    print(f"relaying UDP {port} -> /cmd_vel, /bob_mode", flush=True)
    while True:
        try:
            data, _ = sock.recvfrom(512)
            msg = json.loads(data)
            cmd = msg.get("cmd")
            if cmd is not None and not (len(cmd) == 3 and all(math.isfinite(float(v)) for v in cmd)):
                cmd = None
            mode = msg.get("mode") if msg.get("mode") in ("walk", "sit", "estop") else None
            out.send(cmd, mode)
        except socket.timeout:
            out.send(None, None)
        except (ValueError, TypeError, AttributeError):
            continue


def run(pad, out, teleop):
    dt = 1.0 / RATE
    quiet_after, next_mode, nxt = 0.0, 0.0, time.monotonic()
    while True:
        pressed = pad.poll()
        if "options" in pressed:
            print(f"pad {'connected' if pad.connected else 'not connected'}  driving {teleop.driving}  "
                  f"mode {teleop.mode}  sticks L {pad.lx:+.2f},{pad.ly:+.2f} R {pad.rx:+.2f}  R2 {pad.r2:.2f}",
                  flush=True)
        was_driving = teleop.driving
        teleop.buttons(pressed)
        now = time.monotonic()
        cmd = teleop.command(pad)
        if any(cmd) or (was_driving and not teleop.driving):
            quiet_after = now + TAIL
        send_cmd = cmd if now < quiet_after else None
        mode = None
        if teleop.mode is not None and (teleop.mode_changed or now >= next_mode):
            mode, teleop.mode_changed, next_mode = teleop.mode, False, now + 0.5
        out.send(send_cmd, mode)
        nxt += dt
        time.sleep(max(0.0, nxt - time.monotonic()))
        if time.monotonic() - nxt > 1.0:   # fell behind (laptop slept): don't try to catch up
            nxt = time.monotonic()


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--udp", metavar="HOST[:PORT]", help=f"send to a relay over UDP (port {UDP_PORT}) instead of ROS")
    p.add_argument("--relay", nargs="?", const=UDP_PORT, type=int, metavar="PORT",
                   help="receive ps4_teleop.py --udp packets and publish them on ROS")
    p.add_argument("--test", action="store_true", help="print the commands instead of sending them")
    p.add_argument("--pygame", action="store_true", help="read the pad through pygame even on Linux")
    p.add_argument("--device", help="Linux input device, e.g. /dev/input/event5 (default: find it by name)")
    p.add_argument("--run-max", type=float, default=RUN_MAX, help="forward m/s with R2 fully squeezed")
    p.add_argument("--scale", type=float, default=1.0, help="scale every speed (0.5 = half speed, for a first try)")
    a = p.parse_args()
    if a.relay:
        return relay(a.relay)
    pad = PygamePad() if a.pygame or not sys.platform.startswith("linux") else EvdevPad(a.device)
    out = PrintOut() if a.test else UdpOut(a.udp) if a.udp else RosOut()
    print("press X to start driving (PS = e-stop, triangle = sit, O = stop)", flush=True)
    try:
        run(pad, out, Teleop(a.run_max, a.scale))
    except KeyboardInterrupt:
        out.send((0.0, 0.0, 0.0), None)


if __name__ == "__main__":
    main()
