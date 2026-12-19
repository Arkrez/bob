#!/usr/bin/env python3
"""Play one sim leg on the real one: Webots joint angles in over UDP, Servo 2040 pulses out over USB.

Runs on the Pi (plain python3 + pyserial, no ROS). The Webots bridge sends the front-right leg's
J1/J3/J4 angles as "seq q1 q3 q4" (radians) when the sim is started with scripts/start_sim.sh --mirror PI_IP.
The Servo 2040 runs firmware/servo2040/main.py ("P us1 us2 us3" sets SERVO 1-3).

    python3 rl/leg_mirror.py                       # listen on UDP 9870, drive /dev/ttyACM0
    python3 rl/leg_mirror.py --signs 1,-1,1 --offsets 0,3.5,-2   # per-joint direction and trim (degrees)

Joint angle 0 is the centre pulse (1500 us) with the leg straight out and level. Positive yaw is
counter-clockwise seen from above; positive hip pitch and knee swing the leg down (the sim's convention).
SIGNS flips a servo that turns the other way; OFFSETS is each joint's mounting error (the spline's 14.4
degree steps), in degrees of joint angle. Targets are clamped to the policy's +/-81 degrees and slewed
at MAX_RATE, so a jump in the sim (a reset, a fall) can't snap the real leg. If packets stop, the leg holds.
"""
import argparse
import math
import socket
import time

import serial

TARGET_LIMIT = 0.9 * math.pi / 2     # rad, same as rl/spec.py
US_PER_RAD = 1000 / (math.pi / 2)    # 500..2500 us spans -90..+90 degrees (180-degree servo)
MAX_RATE = 4.0                       # rad/s slew limit on the real leg
RATE_HZ = 50


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=9870)
    ap.add_argument("--serial", default="/dev/ttyACM0")
    ap.add_argument("--signs", default="1,1,1", help="per joint (yaw, hip, knee): 1 or -1")
    ap.add_argument("--offsets", default="0,0,0", help="per joint trim, degrees of joint angle")
    a = ap.parse_args()
    signs = [float(x) for x in a.signs.split(",")]
    offsets = [math.radians(float(x)) for x in a.offsets.split(",")]

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", a.port))
    sock.setblocking(False)
    board = serial.Serial(a.serial, 115200, timeout=0.2)
    board.reset_input_buffer()

    cur = [0.0, 0.0, 0.0]        # the board starts with every servo centred
    target = list(cur)
    last_rx, n_rx, last_print = 0.0, 0, time.monotonic()
    dt = 1.0 / RATE_HZ
    print(f"listening on UDP {a.port}, driving {a.serial}, signs {signs}, offsets {a.offsets} deg", flush=True)
    next_t = time.monotonic()
    while True:
        while True:                                  # keep only the newest packet
            try:
                data, _ = sock.recvfrom(256)
            except BlockingIOError:
                break
            try:
                q = [float(x) for x in data.split()[1:4]]
            except ValueError:
                continue
            if len(q) == 3 and all(math.isfinite(x) for x in q):
                target = [max(-TARGET_LIMIT, min(TARGET_LIMIT, x)) for x in q]
                last_rx, n_rx = time.monotonic(), n_rx + 1
        step = MAX_RATE * dt
        cur = [c + max(-step, min(step, t - c)) for c, t in zip(cur, target)]
        us = [1500 + s * (c + o) * US_PER_RAD for c, s, o in zip(cur, signs, offsets)]
        board.write(("P " + " ".join(f"{u:.0f}" for u in us) + "\n").encode())

        now = time.monotonic()
        if now - last_print >= 1.0:
            age = now - last_rx if last_rx else float("inf")
            print(f"{n_rx:3d} pkt/s  sim deg {[round(math.degrees(t)) for t in target]}  "
                  f"pulses {[round(u) for u in us]}" + ("" if age < 0.5 else "  (no sim data: holding)"),
                  flush=True)
            n_rx, last_print = 0, now
        next_t += dt
        time.sleep(max(0.0, next_t - time.monotonic()))


if __name__ == "__main__":
    main()
