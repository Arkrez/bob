# Palm crab kit

A palm-sized walking crab with two working claws, meant to be sold as a kit. It is separate from the 6-inch pocket crab (`cad/crab`, PR 12).

![Four views of the palm crab](palm-crab.png)

- Shell: about 77 mm (3 in) wide, 103 mm across the side points
- Standing: feet span about 124 x 106 mm; claws reach about 95 mm ahead of center
- Weight: about 181 g by CAD
- 10 micro servos: turn and lift on each of four legs, plus one per claw
- 3D model, simulations and assembly steps: https://claude.ai/artifact/949CNteWcKWhBkKZ8M4C8y (private to Devon)

**Nothing here has run on hardware.** Every result below is a simulation or an estimate.

## Before printing the whole set

1. Buy one GH-S37D servo and measure it. Shops only list 20 x 8.75 x 22 mm. The ear length, screw spacing (25.8 mm), shaft height and horn shape here are guesses, and nearly every printed part depends on them. The sizes are at the top of `design/servo.part.txt` and `design/horn.part.txt`.
2. The controller board is a stand-in block. It still has to be laid out: XIAO ESP32-S3 Sense, ten servo plugs, a charger, a switch and a fuse.
3. There is no firmware or phone app yet.

## Print list

`print/palm_crab_all-plate-1-petg.3mf` holds all the PETG parts on one 220 mm bed (Flashforge Adventurer 5M), in one color. For the colors in the picture, print the STLs by color. The STLs are laid out print side down.

| File | Count | Material | Color |
|---|---|---|---|
| deck | 1 | PETG | cream |
| hip_fr (front right, back left) | 2 | PETG | cream |
| hip_fl (front left, back right) | 2 | PETG | cream |
| shell | 1 | PETG, small supports | blue |
| leg_fr (front right, back left) | 2 | PETG | blue |
| leg_fl (front left, back right) | 2 | PETG | blue |
| cap_r, cap_l | 1 each | PETG | blue |
| palm_r, palm_l | 1 each | PETG, 4 walls, 60% infill | coral |
| pincer_r, pincer_l | 1 each | PETG | coral |
| boot_fr | 4 | TPU | coral |

About 92 g of filament before supports. No screw threads into plastic: all of them go into nuts or brass inserts.

## Parts and cost, one kit

Prices looked up 30 to 31 December 2026, before shipping and tax. "Estimate" means no quote was found.

| Part | Count | Cost | Source |
|---|---|---|---|
| GH-S37D 3.7 g servo | 10 | $40-60 | [$5.90 each](https://7semi.com/mini-micro-3-7g-digital-servo-motor/), [cheaper in packs](https://shop.rcskylite.com/product/5-10-20pcs-pes-gh-s37d-gh-s43d-servo-motor-digital-3-7g-4-3g-mini-micro-servo-for-rc-airplane-helicopter-truck-boat-car-robot/) |
| XIAO ESP32-S3 Sense with camera | 1 | $14-20 | [$13.99 list price](https://gizmodo.com/the-sophisticated-bug-openai-found-in-its-conference-room-can-be-yours-for-13-99-2000825636) |
| 1-cell LiPo, about 600 mAh, 802540 | 1 | $5-6 | [similar 550 mAh packs](https://www.racedayquads.com/collections/tiny-whoop-batteries) |
| Custom board | 1 | $8-15 | Estimate |
| M2 screws (16 of 5 mm, 8 of 8 mm, 4 of 16 mm, 3 of 6 mm), 28 nuts, 3 inserts, 10 longer horn screws | 1 set | $3-5 | Estimate |
| Filament | 92 g | $2-3 | Estimate |
| Box, manual, spare servo | 1 set | $6-10 | Estimate |
| **Total** | | **about $78-120** | |

At twice parts cost it would sell for about $159-239, so $179 is a reasonable first price. Labor, returns, product testing and rules for shipping lithium batteries are not in that figure.

Nearest rival: [Q8bot One](https://www.cnx-software.com/2026/10/08/q8botone-a-palm-sized-open-source-quadruped-robot-with-esp32-c3-dynamixel-smart-actuators/), palm-sized, $199 without its actuators or $599 assembled. It has no claws.

## Simulated results

| Check | Result |
|---|---|
| Walking | 35-40 mm/s forward, back and sideways; turns in place at about 60 deg/s |
| Falls | None over friction 0.4-1.1, 35% extra weight, or a 6 degree slope |
| Servo strength | Walks with 0.2 kg-cm per servo, fails at 0.15. The seller claims 0.6 at 3.6 V |
| Sideways drift | About 15 degrees in 5 s; nothing corrects it yet |
| Grabbing | Picked up a 13 mm, 1.5 g cork |
| Dropped on a leg | 7/10/3 N at the foot, 2.1 times margin (target 1.5) |
| Dropped on a claw | 10 N at the fingertip, 1.6 times margin (target 1.5) |
| Overlaps | Exact check passes standing. Moving, a sampled sweep of every joint is clean; the exact sweep gave no verdict for the deck against the legs |

A poorly bonded print would break in both drop cases (margins 0.79 and 0.50). Claws hold only light things up to about 16 mm. Battery life was not simulated; 20-35 minutes is an estimate.

The caps are drawn 0.1 mm into the claw servos' ears on purpose, so that the screws clamp the servo.

Run the walking test with `pip install mujoco numpy`, then `python sim/walk.py`, or `python sim/rob.py` for the harder cases.
