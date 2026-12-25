# Pocket crab

A small four-legged crab for garden beds. The shell is 6 in (152 mm) across. "6x6 inches" was read as the **body**; with
its legs in a walking stance the feet span about 12.7 in (320 mm). It has two powered arms with claws that pick things
up. The computer model weighs 1.76 kg.

The live, editable design is the 3D Builds page <https://claude.ai/artifact/RRro4AxNGgFf9wYt8MaTry> (private to Devon).
`project/` is a copy of its source and `stl/` holds the printed parts, already turned the way they should sit on the bed.
Walking simulation and training: [`rl/crab`](../../rl/crab/README.md).

The look follows a photo Devon sent: a low red shell, a dark band and visor with a small lit face, smooth legs and big round claws.
The orange dome version with the same joints is in 6de733b.

An earlier version had googly eyes on stalks. Devon asked for them to go; that version is in commit 3adccf4.
The version with fixed, decorative claws is in 0a8ad99.
**The six-legged version, with upright claws, is in 724545d**, for bringing the middle legs back. Its
joints and servos are the same, but its printed parts look different.
**The version whose claws bent up and down at the elbow is in 278c193.** The elbows now fold sideways, so the claws lie flat and
curl in toward each other like a real crab's. The belly deck, upper arms and claw palms changed for that.

## Print list

Everything fits a 180 mm bed. The biggest part is the shell at 152 x 146 x 42 mm. The longest is the belly deck at 175 mm, a tight fit on
a 180 mm bed. Roughly 590 g of PETG in all, plus supports. The shell, visor, shins, upper arms and claws need them.

| File | Copies | Material |
|---|---|---|
| shell | 1 | PETG in red |
| belly_deck, top_deck, brain_tray, coil_cover, band_front, band_back | 1 each | PETG, dark |
| band_side | 2 | PETG, dark |
| visor **or** visor_plain (no face) | 1 | PETG in black, glued into the shell's recess |
| face_light | 2, only with visor | PETG in clear or cyan, glued into the visor |
| shoulder, upper_arm, claw_palm, claw_finger | 1 left and 1 right of each | PETG, 4 walls |
| grip_pad | 4 | TPU, glued to the claw faces |
| hip | 4 | PETG, 5 walls, 60% infill (this is the part that takes the stumble load) |
| thigh, shin | 4 each | PETG, 4 walls |
| foot | 4 | TPU |

No screw threads into printed plastic. The shell closes with four long M3 bolts (about 50 mm) that pass through the decks and the
band into heat-set inserts. The band's sides, the arms and feet use bolts and nuts, and the other screws go into the servos' metal horns or the threaded holes in their own cases.

## What to buy

Only the servo prices were looked up (December 2026). The rest are estimates.

| Item | Cost |
|---|---|
| 12 x Waveshare ST3215 bus servo, 12 V, 30 kg.cm ([product page](https://www.waveshare.com/st3215-servo.htm), $17 to $22 each) | $204 to $264 |
| 4 x Feetech STS3032 for the arm lifts and claws, 6 V, 4.5 kg.cm ([shop page](https://aifitlab.com/products/feetech-sts3032-c036-servo-motor), ~$40 each) | ~$160 |
| 4 x Waveshare SC09 for the arm turns and elbows, 6 V, 2.3 kg.cm ([product page](https://www.waveshare.com/sc09-servo.htm), $9 each) | ~$36 |
| 6 V, 5 A converter for the arms | ~$10 |
| 3-cell 21700 lithium pack, 5000 mAh (54 Wh), with a protection board rated for 10 A or more | ~$35 to $60 |
| Pi Zero 2 W, camera and SD card (records what it sees) | ~$40 |
| Bus servo adapter, IMU, 5 V converter, switch, 10 A fuse | ~$40 |
| Qi receiver coil and 3-cell charger board (5 V in) | ~$25 |
| Filament, inserts, bolts, wire | ~$30 |
| Two small cyan LEDs with resistors for the face, if wanted | ~$2 |
| **Total** | **~$580 to $670** |

A wireless pad that delivers about 10 W needs roughly 5 to 7 hours for a full charge.

## Arms

Each arm has four servos: turn, lift, elbow and claw. The elbow folds sideways. The arm reaches about 12 cm from the shoulder and opens wide enough for
things up to about 20 mm (0.8 in). The moving finger leans in 14 degrees, so the tips shut first and hook round what they
hold. The soft pads have a lip at the tip and raised sides for the same reason.

- **Lift:** about 75 g (2.6 oz) per arm if it is held up continuously. That is calculated from the servos' rated torque.
- **Good for:** picking up stones, twigs, fallen fruit and seed pods. **Not for** pulling rooted weeds or anything heavier.
- **Wiring:** the arm servos need their own 6 V supply with a shared ground. The leg servos run at 12 V, which would burn
  out the arm servos. The SC09 and STS3032 use two different command formats on the same kind of bus, so the code must
  address each in its own way.
- Set a torque limit on the claw servos, because holding something keeps them pushing.

The lit face is only a printed insert with room for an LED behind it. The LED and its wiring are not designed in detail.

The four M3 holes between the arms can still hold a small garden tool. No tool has been designed yet.

## Before printing or powering it

- **Measure the arm servos too.** Their case, ears and horn sizes come from shop listings.
- **Measure a real servo first.** The gap between the two horns (40 mm, `horn_span`) is a guess, and so are the camera's
  hole spacing and the board outlines. Print one hip and one thigh and try them on a servo before printing four.
- Strength was estimated for two cases only. An arm shoulder with 5 N down and 3 N sideways at the claw tip has about 3.4x
  margin. The hip, when 1.9 kg of robot lands on one foot at 1.7 g with a sideways drag, has about 2.6x margin for a typical print, but a poor print could break at about that load. The upper
  arm, claws, thigh, shin and screws were not tested.
- An arm can bump a front leg or the other arm if both are sent to the wrong place. The claws
  can hit each other in many poses, so the control code must keep them apart: swing an arm out before folding its elbow in. In the
  simulated walk the arms stay at least 4.4 mm from the legs and each other, and in 16 simulated grabs at least 2.7 mm. Other
  poses were not checked.
- 12 stalled leg servos could ask for about 32 A, and the arms add more. Use a protected pack and a fuse, and cap servo torque in software.
- The charging coil sits near the lithium pack. Do not leave it charging unattended until its temperature has been checked.
- It is not waterproof and the legs can pinch.
- Someone qualified should look over the electrical side before it is used.
