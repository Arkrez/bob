# Remote-controlled robotic hand, and a fleet of them

An adult-size right hand you print, with six MG90S servos hidden in the palm. Every hand joins your Wi-Fi. One control page moves one hand, a group, or all of them.

![The hand](hand.png)

**Nothing here has run on a real hand yet.** Movement, grip and strength come from simulation, and the control software was tested with 50 simulated hands. Build one hand before you order parts for a fleet, and have someone qualified check the design before you use it.

3D model, animated assembly steps and tests: https://claude.ai/artifact/T1DT96RPexkDQKCBpubTAm

## What it should do

| | |
|---|---|
| Moves | Four fingers curl on their own. The thumb swings across the palm and closes |
| Grip | In simulation, holds a 50 mm, 60 g rubber ball at 0.12 N·m per joint. It dropped a tennis ball in an early trial |
| Fingertip force | About 2 N (200 g) with a finger straight, a hand estimate |
| Weight | About 470 g with its stand |
| Print | About 330 g PETG and 16 g TPU, five plates, fits the A1 mini |

## Weak spots

- **Fingers, shoved sideways.** At 20 N (2 kg) on the index finger's middle joint, the simulated margin is 1.3. The goal was 2, and a poor print could break at about 13 N. Don't let people pull on them.
- The thumb's base holds 10 N at a margin of 2.3. The push rod's lever has a strength margin of 4.7, but the solver couldn't judge its buckling reliably.
- The servo sizes are a seller's figures. Horn sizes are guesses. **Measure one real servo and horn first.** Clones differ by up to 0.5 mm.
- The drawn push rods stay upright, while real ones lean 1 to 3 mm. That is why the model shows them overlapping by up to 1.5 mm.
- There is no force sensing. A servo that can't reach its angle keeps pushing and heats up, so a hand lets go after 60 s without a new pose.
- It isn't for people to hold or wear, or for lifting anything that could hurt someone if dropped.

## Set up

1. **Hub.** On a computer on the same Wi-Fi: `python3 hub/hub.py`. It needs only Python 3.8 or newer. It prints the fleet key and the control page's address. Add `--lan` to open the page on a phone too.
2. **Program.** Open `firmware/robot_hand/robot_hand.ino` in the Arduino IDE with "esp32 by Espressif Systems" installed. Choose XIAO_ESP32C3. Put your Wi-Fi name, password and the fleet key in `config.h`. Every hand gets the same program. Don't commit that file once it holds your password.
3. **Wake** a hand on the page before it moves. For a new hand, use "Set up one hand" to reverse or trim each joint.

To try the page with no hands: `g++ -O2 -o sim_hands tests/sim_hands.cpp && ./sim_hands 12 YOUR_FLEET_KEY`, with the hub running on that computer.

From outside your home, reach the hub's computer through a private VPN. Don't open its port to the internet: the page has no encryption of its own.

## If something goes wrong

- **Stop all**, or Esc, freezes every hand, and they ignore poses until you press Wake.
- If the page closes or the Wi-Fi drops, a hand freezes within about 3 s and goes limp about 10 s later. A limp hand drops what it holds.
- Hands only obey messages signed with the fleet key, and old messages can't be replayed.
- This is software, not a safety system. To be sure, unplug the hand.

## Wiring

5 V supply, center positive, 5 A preferred. Six servos stalled at once could draw about 4.2 A (0.7 A each, one seller's measurement). **A 12 V supply has the same plug and would destroy the servos.**

| Wire | To |
|---|---|
| Servo red, capacitor + (1000 µF) | Jack 5 V directly |
| Servo brown, capacitor −, XIAO GND | Jack ground |
| XIAO 5V | Jack 5 V through a 1N5819 diode, stripe toward the XIAO |
| Signals | index D1, middle D2, ring D3, pinky D4, Thumb across D5, Thumb close D10 |

## Cost (US prices seen 2026-12-30, before shipping and tax)

| | One hand | 10 hands | 50 hands |
|---|---|---|---|
| Servos | $30 | $267 | $1,335 |
| XIAO ESP32-C3 | $6 | $60 | $298 |
| 5 V 4 A supply | $15 | $135 | $673 |
| Filament (estimate) | $8 | $80 | $400 |
| Screws, rods, inserts, wire, jack (estimate) | $12 | $80 | $300 |
| **Total** | **about $70** | **about $620** | **about $3,000** |

Sources: [MG90S $4.95](https://www.pishop.us/product/mg90s-micro-servo-metal-gear/), [ten for $44.48](https://www.ebay.com/itm/287494625879) (one listing left, so 50 hands' worth is an extrapolation), [XIAO $5.95](https://www.robotshop.com/products/seeedstudio-xiao-esp32c3-tiny-mcu-w-wi-fi-ble), [supply $14.95, $13.46 from ten](https://www.adafruit.com/products/1466) (out of stock there). For comparison, the ready-made [Amazing Hand kit is $99](https://www.seeedstudio.com/Amazing-Hand-Right-Hand-The-Open-Source-Robotic-Hand-Developer-Kit.html), with eight servos.

## Tests

`python3 tests/test_fleet.py` runs the hub against simulated hands that use the same `hand_core.h` as the real ones. The firmware compiles and links for the XIAO ESP32-C3 with the Arduino core 4.0.0. It has not been run on a board.

`cad/gen.py` writes the parts in `cad/parts`, which the 3D Builds page reads. `print/` holds the print files, with walls, infill and supports set. Print one finger first.
