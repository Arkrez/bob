# Pocket crab

A small six-legged crab for garden beds. The shell is 6 in (152 mm) across. "6x6 inches" was read as the **body**; with
its legs in a walking stance the feet span about 12.7 in (320 mm). The computer model weighs 1.89 kg.

The live, editable design is the 3D Builds page <https://claude.ai/artifact/RRro4AxNGgFf9wYt8MaTry> (private to Devon).
`project/` is a copy of its source and `stl/` holds the printed parts, already turned the way they should sit on the bed.
Walking simulation and training: [`rl/crab`](../../rl/crab/README.md).

An earlier version had googly eyes on stalks. Devon asked for them to go; that version is in commit 3adccf4.

## Print list

Everything fits a 180 mm bed. The biggest part is the shell at 167 x 153 x 85 mm. Roughly 540 g of PETG in all.

| File | Copies | Material |
|---|---|---|
| shell, belly_deck, top_deck, brain_tray, coil_cover | 1 each | PETG |
| claw_left, claw_right | 1 each | PETG |
| hip | 6 | PETG, 5 walls, 60% infill (this is the part that takes the stumble load) |
| thigh, shin | 6 each | PETG, 4 walls |
| foot | 6 | TPU |
| cheek | 2 | PLA in pink |

No screw threads into printed plastic. The shell closes with four M3 bolts into heat-set inserts, the claws and feet use
bolts and nuts, and the other screws go into the servos' metal horns or the threaded holes in their own cases.

## What to buy

Only the servo price was looked up (December 2026). The rest are estimates.

| Item | Cost |
|---|---|
| 18 x Waveshare ST3215 bus servo, 12 V, 30 kg.cm ([product page](https://www.waveshare.com/st3215-servo.htm), $17 to $22 each) | $306 to $396 |
| 3-cell 21700 lithium pack, 5000 mAh (54 Wh), with a protection board rated for 10 A or more | ~$35 to $60 |
| Pi Zero 2 W, camera and SD card (records what it sees) | ~$40 |
| Bus servo adapter, IMU, 5 V converter, switch, 10 A fuse | ~$40 |
| Qi receiver coil and 3-cell charger board (5 V in) | ~$25 |
| Filament, inserts, bolts, wire | ~$30 |
| **Total** | **~$475 to $590** |

A wireless pad that delivers about 10 W needs roughly 5 to 7 hours for a full charge.

## Tool rail

The claws bolt to a rail under the face with four M3 bolts. Take them off and the same holes hold a garden tool. The
simulator walks with up to 200 g there. No garden tool has been designed yet.

## Before printing or powering it

- **Measure a real servo first.** The gap between the two horns (40 mm, `horn_span`) is a guess, and so are the camera's
  hole spacing and the board outlines. Print one hip and one thigh and try them on a servo before printing six.
- Strength was estimated for one case only: the hip when 2.1 kg of robot lands on one foot at 1.7 g with a sideways drag.
  The estimate is 2.4x margin for a typical print, but a poor print could break slightly below that load. The thigh,
  shin and screws were not tested.
- 18 stalled servos could ask for about 48 A. Use a protected pack and a fuse, and cap servo torque in software.
- The charging coil sits near the lithium pack. Do not leave it charging unattended until its temperature has been checked.
- It is not waterproof and the legs can pinch.
- Someone qualified should look over the electrical side before it is used.
