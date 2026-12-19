#!/usr/bin/env python3
"""On the Pi: play the joint targets that sim_to_real.py sends from the sim on Bob's 12 servos.

    sudo systemctl stop bob-servo-ui                 # one program at a time on the Servo 2040
    ~/mpvenv/bin/python ~/bob/rl/real_mirror.py      # UDP 9871 in, Servo 2040 out; Ctrl-C to stop

Packets: JSON {"seq": n, "q": [12 joint targets, rad, policy order]}. Pins, signs and trims from
rl/servo_calib.json. Safety as servo2040_bridge.py (the same Slew): targets clamped to +/-81 deg, the first
move after start or after a pause of over 1 s at 0.8 rad/s (about 1.5 s into the standing pose), then up to
8 rad/s; with no packet for 0.5 s it stops writing and the servos hold where they are.
"""

import glob
import json
import pathlib
import socket
import sys
import time

import serial

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import servo_map  # noqa: E402
from servo2040_bridge import RATE_HZ, Slew  # noqa: E402

PORT = 9871


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else (glob.glob("/dev/serial/by-id/*MicroPython*") or ["/dev/ttyACM0"])[0]
    board = serial.Serial(port, 115200, timeout=0.05)
    smap = servo_map.ServoMap()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", PORT))
    sock.setblocking(False)
    slew, last_seq, got = Slew(), -1, 0
    print(f"listening on UDP {PORT}, driving {port}; pins {smap.pins}", flush=True)
    nxt = time.monotonic()
    try:
        while True:
            while True:   # newest packet wins
                try:
                    msg = json.loads(sock.recv(2048))
                except BlockingIOError:
                    break
                except ValueError:
                    continue
                if msg.get("seq", 0) < last_seq and msg.get("seq", 0) > 5:   # old packet (a restart resets seq)
                    continue
                last_seq = msg.get("seq", 0)
                if slew.command(msg.get("q", []), time.monotonic()):
                    got += 1
                    if got == 1:
                        print("sim connected: easing into its pose", flush=True)
            pos = slew.step(time.monotonic())
            if pos is not None:
                board.write(servo_map.line(smap.policy_pulses(pos)).encode())
            nxt += 1 / RATE_HZ
            time.sleep(max(0.0, nxt - time.monotonic()))
    except KeyboardInterrupt:
        print("stopped; servos hold their last pose", flush=True)


if __name__ == "__main__":
    main()
