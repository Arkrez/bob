# Servo 2040 firmware for Bob (Pimoroni MicroPython): pulse widths in over USB serial, servos out.
#
# It knows nothing about legs: it drives the board's servo pins 1-16, numbered as printed. Which joint is on
# which pin lives in rl/servo_calib.json on the Pi. Commands, one per line:
#   P <us1> <us2> ... <usK>   set pins 1..K to these pulse widths (us), clamped to 600..2400; K up to 16
#   ?                         reply "bob-servo2040 V=<servo rail volts> I=<amps>"
# At power-up every pin goes to 1500 us (joint angle 0) and holds there. A pin keeps its last pulse when commands
# stop: a servo never goes limp on its own.
#
# Don't use pins 17 and 18: the chip has 16 hardware PWM outputs, and 17/18 share theirs with pins 1/2, so a
# servo there copies (and fights) the one on pin 1 or 2.
# Flash: mpremote cp firmware/servo2040/main.py :main.py + reset
import select
import sys
from machine import Pin
from pimoroni import Analog, AnalogMux
from servo import Servo, servo2040

PINS = 16
CENTRE_US = 1500
PULSE_MIN, PULSE_MAX = 600, 2400

servos = [Servo(servo2040.SERVO_1 + i) for i in range(PINS)]
for s in servos:
    s.pulse(CENTRE_US)     # also enables the output

mux = AnalogMux(servo2040.ADC_ADDR_0, servo2040.ADC_ADDR_1, servo2040.ADC_ADDR_2,
                muxed_pin=Pin(servo2040.SHARED_ADC))
volts = Analog(servo2040.SHARED_ADC, servo2040.VOLTAGE_GAIN)
amps = Analog(servo2040.SHARED_ADC, servo2040.CURRENT_GAIN, servo2040.SHUNT_RESISTOR, servo2040.CURRENT_OFFSET)


def status():
    mux.select(servo2040.VOLTAGE_SENSE_ADDR)
    v = volts.read_voltage()
    mux.select(servo2040.CURRENT_SENSE_ADDR)
    return "bob-servo2040 V=%.2f I=%.2f" % (v, amps.read_current())


print("pins 1-%d held at %d us; send 'P us1 us2 ...'" % (PINS, CENTRE_US))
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
    except Exception as e:   # a garbled line must never stop the loop
        print("ERR", e)
