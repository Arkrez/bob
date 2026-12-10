# Servo 2040 firmware for Bob (Pimoroni MicroPython): pulses in over USB serial, servos out.
#
# On power-up every servo in use (SERVO 1..N) goes to its centre pulse (1500 us = joint angle 0: leg straight
# out and level) and holds there until commands arrive. Commands, one per line:
#   P <us1> <us2> ... <usK>   set SERVO 1..K to these pulse widths (us), clamped to PULSE_MIN..PULSE_MAX
#   ?                         reply "bob-servo2040 <N> V=<servo rail volts> I=<amps>"
#   D                         connection check: nudge each servo ~3.6 deg and back, one at a time, and reply
#                             "D <a1> ... <aN>", the extra current (A) each one drew. A servo that is plugged in and
#                             powered draws a clear spike (tens of mA or more); an empty channel draws nothing.
# A servo keeps its last pulse when commands stop: it never goes limp on its own.
# Flash: mpremote cp firmware/servo2040/main.py :main.py   (then reset the board)
import select
import sys
import time
from machine import Pin
from pimoroni import Analog, AnalogMux
from servo import ServoCluster, servo2040

N = 12                     # SERVO 1-3 front-left, 4-6 front-right, 7-9 rear-left, 10-12 rear-right (yaw, hip, knee)
# Physical SERVO header (1-18) for each logical servo. Headers 2 and 7 gave trouble on the assembled robot,
# so front-left hip pitch is on header 17 and rear-left hip yaw on header 18 (Dec 2026).
PINS = [1, 17, 3, 4, 5, 6, 18, 8, 9, 10, 11, 12]
RAW = False                # True: drive all 18 headers in printed order (wiring check with BOB_RAW=1 servo_ui.py)
if RAW:
    N, PINS = 18, list(range(1, 19))
CENTRE_US = 1500
PULSE_MIN, PULSE_MAX = 600, 2400

# One ServoCluster (PIO) for all of them. Not separate Servo objects: the RP2040 has 16 PWM outputs for 18
# headers, so headers 17 and 18 share hardware PWM with headers 1 and 2 (GPIO 16/17 = GPIO 0/1, slice 0). With
# Servo objects a servo on 17 or 18 gets header 1's or 2's pulse, and the two fight (twitching).
cluster = ServoCluster(0, 0, [servo2040.SERVO_1 + p - 1 for p in PINS])


class _One:
    """Servo-like handle on one cluster output (pulse() to read, pulse(us) to set)."""

    def __init__(self, i):
        self.i = i

    def pulse(self, us=None):
        if us is None:
            return cluster.pulse(self.i)
        cluster.pulse(self.i, us)


servos = [_One(i) for i in range(N)]
for s in servos:
    s.pulse(CENTRE_US)
cluster.enable_all()

mux = AnalogMux(servo2040.ADC_ADDR_0, servo2040.ADC_ADDR_1, servo2040.ADC_ADDR_2,
                muxed_pin=Pin(servo2040.SHARED_ADC))
volts = Analog(servo2040.SHARED_ADC, servo2040.VOLTAGE_GAIN)
amps = Analog(servo2040.SHARED_ADC, servo2040.CURRENT_GAIN, servo2040.SHUNT_RESISTOR, servo2040.CURRENT_OFFSET)


def status():
    mux.select(servo2040.VOLTAGE_SENSE_ADDR)
    v = volts.read_voltage()
    mux.select(servo2040.CURRENT_SENSE_ADDR)
    return "bob-servo2040 %d V=%.2f I=%.2f" % (N, v, amps.read_current())


def current(n=1):
    mux.select(servo2040.CURRENT_SENSE_ADDR)
    return sum(amps.read_current() for _ in range(n)) / n


def detect(nudge=40, settle_ms=200):
    out = []
    for s in servos:
        p = s.pulse()
        base = current(8)
        s.pulse(p + nudge if p + nudge <= PULSE_MAX else p - nudge)
        t0, peak = time.ticks_ms(), base
        while time.ticks_diff(time.ticks_ms(), t0) < settle_ms:
            peak = max(peak, current())
        s.pulse(p)
        time.sleep_ms(settle_ms)
        out.append(peak - base)
    return "D " + " ".join("%.3f" % a for a in out)


print("SERVO 1-%d held at %d us; send 'P us1 us2 ...'" % (N, CENTRE_US))
poll = select.poll()
poll.register(sys.stdin, select.POLLIN)
while True:
    if not poll.poll(1000):
        continue
    line = sys.stdin.readline().strip()
    if not line:
        continue
    try:
        if line[0] == "P":
            for s, us in zip(servos, line[1:].split()):
                s.pulse(min(PULSE_MAX, max(PULSE_MIN, int(float(us)))))
        elif line[0] == "?":
            print(status())
        elif line[0] == "D":
            print(detect())
    except Exception as e:   # a garbled line must never stop the loop
        print("ERR", e)
