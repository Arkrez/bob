#!/usr/bin/env python3
"""Move the Servo 2040's servos by hand, one command at a time. Runs on the Pi (needs pyserial):

    ~/mpvenv/bin/python ~/bob/rl/servo_jog.py

Commands (angles are degrees from centre; 0 = leg straight out and level):
    1 45        servo 1 to +45 deg          (servos: 1 hip yaw, 2 hip pitch, 3 knee)
    2 -30       servo 2 to -30 deg
    a 0         all servos to 0 (centre)
    1 max       servo 1 to +81 deg   (min = -81, c = 0)
    s 1         sweep servo 1: 0 -> +81 -> -81 -> 0, slowly
    us 1 1800   servo 1 to a raw pulse width in microseconds (600..2400)
    ?           board voltage and current, and where each servo is
    q           quit (servos keep holding where they are)

Every move ramps at RATE deg/s, so nothing snaps. Limits are +/-81 deg (600..2400 us), the same as the
firmware and the walking policy. The script assumes the servos start at centre, which is true right after
the board powers up or resets. If something else (leg_mirror.py) moved them, send "a 0" first and stand clear.
The servo is a 180-degree type: 1500 us = 0, 9 deg per 100 us.
"""
import sys
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
N = 3
NAMES = ["hip yaw", "hip pitch", "knee"]
LIMIT = 81.0
US_PER_DEG = 1000 / 90
RATE = 60.0       # deg/s
HZ = 50


def us(deg):
    return 1500 + deg * US_PER_DEG


def main():
    board = serial.Serial(PORT, 115200, timeout=0.3)
    time.sleep(0.2)
    board.reset_input_buffer()
    pos = [0.0] * N

    def send():
        board.write(("P " + " ".join(f"{us(d):.0f}" for d in pos) + "\n").encode())

    def move(i_list, deg):
        deg = max(-LIMIT, min(LIMIT, deg))
        step = RATE / HZ
        while any(abs(pos[i] - deg) > 1e-6 for i in i_list):
            for i in i_list:
                pos[i] += max(-step, min(step, deg - pos[i]))
            send()
            time.sleep(1 / HZ)

    def status():
        board.reset_input_buffer()
        board.write(b"?\n")
        reply = board.readline().decode(errors="replace").strip() or "(no reply from the board)"
        print(" ", reply)
        for i in range(N):
            print(f"  servo {i + 1} ({NAMES[i]}): {pos[i]:+.0f} deg = {us(pos[i]):.0f} us")

    print(__doc__.split("Every move")[0].split("Commands")[1].rstrip())
    status()
    while True:
        try:
            parts = input("jog> ").strip().lower().split()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not parts:
            continue
        try:
            if parts[0] == "q":
                break
            if parts[0] == "?":
                status()
                continue
            if parts[0] == "us":
                i, p = int(parts[1]) - 1, float(parts[2])
                move([i], (max(600, min(2400, p)) - 1500) / US_PER_DEG)
            elif parts[0] == "s":
                i = int(parts[1]) - 1
                for d in (LIMIT, -LIMIT, 0):
                    move([i], d)
                    time.sleep(0.5)
            else:
                idx = list(range(N)) if parts[0] == "a" else [int(parts[0]) - 1]
                if any(not 0 <= i < N for i in idx):
                    raise ValueError
                word = parts[1]
                deg = {"max": LIMIT, "min": -LIMIT, "c": 0.0}.get(word)
                move(idx, float(word) if deg is None else deg)
            print("  " + "  ".join(f"{i + 1}:{pos[i]:+.0f}°" for i in range(N)))
        except (ValueError, IndexError):
            print("  ?? try: 1 45 | a 0 | 2 max | s 3 | us 1 1800 | ? | q")
    board.close()


if __name__ == "__main__":
    main()
