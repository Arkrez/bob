"""Which servo pin each of Bob's 12 joints is on, which way it turns, and its trim: rl/servo_calib.json.

Used by servo_ui.py (the slider page) and servo2040_bridge.py (the walking policy), so a re-plugged servo or a
new trim is one edit in one file. The Servo 2040 firmware knows nothing about legs: it takes pulse widths for
its pins 1-16, numbered as printed on the board.

Angles are the sim's joint angles (rocky_bob.xml): 0 = leg straight out and level; yaw positive counter-clockwise
seen from above; hip and knee positive swing the leg down. Pulse = 1500 us + sign * (angle + trim) * 1000 us / 90 deg.
sign is -1 for a servo mounted the other way round; trim (degrees) is its mounting error, the angle to add so
that 0 really is straight out and level.
"""

import json
import math
import pathlib

LEGS = ["front-left", "front-right", "rear-left", "rear-right"]
JOINTS = ["yaw", "hip", "knee"]
POLICY_LEGS = ["rear-right", "rear-left", "front-left", "front-right"]   # the policy's leg0..leg3
DEFAULT = pathlib.Path(__file__).resolve().parent / "servo_calib.json"
PINS = 16                        # the firmware drives pins 1-16 (17/18 share PWM with 1/2)
LIMIT_DEG = 81.0                 # the policy's TARGET_LIMIT, 0.9 * 90 deg
US_PER_DEG = 1000 / 90
PULSE_MIN, PULSE_MAX = 600, 2400


class ServoMap:
    """Joints in page order: LEGS x JOINTS (front-left yaw, hip, knee, front-right yaw, ...)."""

    def __init__(self, path=DEFAULT):
        c = json.loads(pathlib.Path(path).read_text())
        self.pins, self.signs, self.trims = [], [], []
        for leg in LEGS:
            j = c[leg]
            self.pins += [int(p) for p in j["pins"]]
            self.signs += [float(s) for s in j.get("signs", [1, 1, 1])]
            self.trims += [float(t) for t in j.get("trims_deg", [0, 0, 0])]
        if (len(self.pins) != 12 or len(set(self.pins)) != 12 or not all(1 <= p <= PINS for p in self.pins)
                or len(self.signs) != 12 or len(self.trims) != 12 or any(s not in (1.0, -1.0) for s in self.signs)):
            raise ValueError(f"{path}: each leg needs 3 different pins (1-{PINS}), signs +1/-1 and trims_deg")
        self.names = [f"{leg} {joint}" for leg in LEGS for joint in JOINTS]
        # policy joint k (leg k // 3, joint k % 3) is page joint POLICY[k]
        self.policy = [3 * LEGS.index(leg) + j for leg in POLICY_LEGS for j in range(3)]

    def pulses(self, deg):
        """12 joint angles (degrees, page order) -> pulse widths for pins 1..16 (unused pins 1500)."""
        out = [1500.0] * PINS
        for i, a in enumerate(deg):
            a = max(-LIMIT_DEG, min(LIMIT_DEG, a))
            us = 1500 + self.signs[i] * (a + self.trims[i]) * US_PER_DEG
            out[self.pins[i] - 1] = max(PULSE_MIN, min(PULSE_MAX, us))
        return out

    def policy_pulses(self, rad):
        """12 joint angles (radians, policy order: leg0 yaw, hip, knee, leg1 ...) -> pulses for pins 1..16."""
        deg = [0.0] * 12
        for k, a in enumerate(rad):
            deg[self.policy[k]] = math.degrees(a)
        return self.pulses(deg)


def line(us):
    """The firmware's command for these pulse widths."""
    return "P " + " ".join(f"{u:.0f}" for u in us) + "\n"
