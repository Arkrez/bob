# Rocky-Bob

Bob, rebuilt to look like Rocky from *Project Hail Mary*. The body is a hollow, low-poly boulder with lumps on top and a flat base, so it can sit on the ground. Four craggy legs, each with three HobbyPark 25 kg servos, radiate out from it. The top lifts off like a crab's shell so you can reach the electronics.

![preview](preview.png)

## Generating the files

All the geometry is parametric: `leg.py` defines the leg and `body.py` defines the rock. Edit a value at the top of either file and re-run:

```bash
pip install cadquery
python build.py
```

| Output | Use |
| --- | --- |
| `step/rocky_bob_assembly.step` | Open in Fusion 360. The whole robot in the zero pose, coloured, with dummy servos, boards and PSU. |
| `step/rocky_bob_standing.step` | The same robot in a standing pose. |
| `step/<part>.step`, `stl/<part>.stl` | Printed parts. Print the four `rock_base_*` pieces (they fit a 180 mm bed; `rock_base` is the one-piece version), `rock_lid` and `mustache` once each. Print `hip_pod`, `coxa`, `femur`, `tibia` and `foot` (TPU) four times each. `coxa` is the stronger hip-yaw coxa v2 from `variants/yaw_oldpod/` (see `variants/YAW_README.md`). |
| `sim/rocky_bob.urdf` | The full robot: `base_link`, then `leg0`–`leg3`, with joints `joint1/3/4_legN`. Inertials are computed from the CAD. |
| `sim/protos/RockyBob.proto`, `sim/worlds/rocky_bob.wbt` | Webots version. It uses an `<extern>` controller, the robot is named `Bob`, and the motor names match `controllers/bob_ros2_external.py`. Each foot has a `legN_foot` touch sensor. |

## The rock

- **Size:** the base is 248 × 227 mm, so it fits a 256 mm print bed. The whole rock is about 150 mm tall, or 177 mm to the top of the lidar.
- **Shape:** the rock is a convex shape made from many flat faces. Each leg bolts to one of those faces, and because the shape is convex, a leg can never swing into the shell.
- **Look:** the shape comes from `RX/RY/RZ`, `FACETS`, `ROUGHNESS` and `SEED`. Change `SEED` to get a different rock, and `LUMP_SEEDS` to get different lumps.
- **Lid:** the lid splits off at `Z_SPLIT` = 88 mm. A 6 mm lip on the base locates it. Four 6 × 3 mm disc magnets hold it on: one in each post on the base and one in each boss inside the lid. Check the magnet polarity before gluing them in.
- **Leg pads:** each pad has 4 × M3 clearance holes with nut traps on the inside, plus a slot for the servo wires.

## Inside

Everything in [PARTS.md](PARTS.md) has a place, checked by `python fit_check.py` (see PARTS.md for the
layout and the wiring).

- **Front half (+X):** electronics.
  - Raspberry Pi 5 with its active cooler, flat on four standoffs. Its USB ports face the side wall (47 mm
    of room for the plugs), its USB-C power socket faces the divider and plugs in through the notch.
  - Pimoroni Servo 2040 standing upright on four standoffs on the front face of the divider, above the Pi,
    servo headers facing the nose.
  - BNO085 IMU on a small shelf on the divider beside the Servo 2040, flat, x forward.
  - A Raspberry Pi Camera Module 3 behind a flat window on the nose, 70 mm up. It has a 14 mm lens hole and four M2 standoffs on the board's 21 × 12.5 mm pattern. Check the hole and lens positions against your board; the values are in `body.py` (`CAM_*`). The ribbon runs back to the Pi's camera connector.
  - The Mini ToF Imager behind a window in the chamfer under the nose, on two standoffs.
  - The boards use **M2.5** screws, not M3, because their holes are 2.7 mm. The standoffs have 2.2 mm pilot holes.
- **Divider:** a wall splits the two halves. A 54 × 22 mm notch at its base lets cables through.
- **Back half (−X):** power bay.
  - The 3S battery (75 × 34 × 26.5 mm) between four L-shaped corner guides, under a 20 mm velcro strap.
  - The Pi 5 converter on edge against the back of the divider, and the UBEC on the floor beside the battery.
  - A 30 × 22 mm hole in the back wall for the main rocker switch.
  - Change a part's size or position in `body.py`, then re-run `fit_check.py` and `build.py`. The guides, strap loops, assembly and sim mass all update.

## Legs

The kinematics are the same as Bob's current CAD model, so the existing controller topics still apply:

- hip yaw (`joint1`, Z axis)
- 107.2 mm to hip pitch (`joint3`, Y axis)
- 107.2 mm to the knee (`joint4`, Y axis)
- 160 mm to the foot

Each leg points straight out from its corner at 225°, 135°, 45° and −45° (leg0–leg3). The hip axis is 60 mm above the base. A positive pitch swings the leg down. With `joint3 = 0.6` and `joint4 = 1.3` rad, the body stands about 135 mm off the ground. In the sim, the robot starts resting on its flat base.

Hardware for each joint:

- 4 × M3 × 12 through the servo tabs into M3 hex nuts, fitted before the servo. The two nuts at the far end slide
  in from the sides of the holder; the two at the spline end slide in from the holder's end face (the cable channel
  runs between them). Flats against the slot walls; push each one in until it stops under its hole.
- The servo's single-sided 25T clamp arm (35 × 15 × 6 mm, M3-threaded holes 20 and 24 mm from the shaft) points along the child link and sits between the two ribs on the cheek's inside face. Push its clamp hub onto the spline, slide it up until it meets the cheek, and tighten the clamp screw. Then fit 2 × M3 × 10 through the cheek into the arm's threaded holes.
- 1 × M3 × 8 pivot screw up through the bottom cheek and the holder floor, into a plain M3 hex nut trapped in
  the 2.6 mm pocket under the servo (fit the nut before the servo). An M3 × 10 would hit the servo case.

Each hip pod bolts to its pad with 4 × M3 × 12 and nuts. The pebble foot (TPU) fastens with an M3 × 25 into the shin.

## Lidar

A Slamtec **RPLIDAR C1** (55.6 × 55.6 × 41.3 mm, 110 g) stands on a hollow plinth in the middle of the lid, in place of the middle lump.

- **Mount:** a 2 mm deep square pocket with 0.4 mm clearance locates it. The plinth top is a 3 mm plate, so M2.5 × 6 screws from underneath go about 3 mm into the C1's base (Slamtec allows at most 4 mm).
- **Holes:** the C1 has four M2.5 holes in its base, but the datasheet text doesn't give their spacing. `LIDAR_HOLES` in `body.py` is empty, so either measure your unit and list the holes there, or drill the plate with the lidar as a template.
- **Cable:** a 16 × 8 mm slot at the back of the pocket drops the cable into the cavity, to the USB adapter on the Pi.
- **View:** the scan plane is about 166 mm above the base (`LIDAR_SCAN_Z`), roughly 36 cm off the floor when standing. Nothing on the robot reaches it: the highest lump is at 141 mm.
- **Sim:** the robot gets a Webots `Lidar` (360°, 500 points, 0.05–12 m, 1 cm noise) and a MuJoCo `lidar` site; see `rl/README.md`.

## Floor sensor

A SparkFun Qwiic **Mini** ToF Imager, VL53L5CX (SEN-19013; [Amazon](https://www.amazon.com/dp/B09YWSLVV9)), looks at the floor ahead so Bob can see steps the lidar can't. It sits behind a 6 mm window in a 24° chamfer along the bottom of the nose, under the mustache, so his look barely changes. The 1 × 0.5 in board mounts long side horizontal on two standoffs, through the two M3 holes along one long edge, with that edge up. The sensor is on the back of the board, facing the window, and its Qwiic cable runs back to the Pi.

The positions come from SparkFun's board file for the Mini (`TOF_*` in `body.py`): check them against the part.

## Mustache

The lidar looks like a top hat, so Bob has a handlebar mustache to match (`mustache.stl`). It's a 3 mm shell, 90 mm across, that follows the rock's facets just under the camera "nose". Print it in dark brown or black, face down, and glue it on. Its centre stays below the lens hole and out of the camera's view. The shape is set by `STACHE_LINE` (centreline), `STACHE_R` (thickness along it), `STACHE_Z` and `STACHE_SCALE` in `body.py`.

## Checked

- Every part is a single valid solid.
- The servos, boards, PSU and lidar placeholders fit without overlapping anything.
- The pad holes line up with the hip pod holes.
- The legs stay clear of the rock with each joint at ±80°.
- Neighbouring legs stay clear of each other in the zero and standing poses.

## Not checked

- The files have not been opened in Fusion.
- The C1's hole spacing and the height of its laser above its base (taken as 28 mm) are not from a drawing. Check them on the part.
- The HobbyPark 25 kg servo and horn dimensions come from seller drawings, which vary. Measure your parts and update the values in `leg.py`.
- The robot weighs about 2.7 kg in the sim: the parts in PARTS.md, plus estimates for the wiring, the Pi's cooler and the screws (`ESTIMATED_MASS` in `body.py`, `SERVO_HARDWARE` in `leg.py`). Weigh the real parts and update those. Standing takes about 10% of the 25 kg servos' stall torque, so there's headroom, but check that the hip-pitch servos hold the stance before trusting the gait.

## Printing

- The base is too big to print flat in one go (tilted, its holes sagged), so it prints as four pieces,
  `stl/rock_base_{front_left,front_right,back_left,back_right}.stl`, each floor-down with tree supports
  (`body.base_pieces`). They fit the A1 mini: `gcode/a1mini/B1_base_front_left`, `B2_base_back_left` and
  `B3_base_right_pair` (the two small pieces together), about 14 h and 350 g in all.
  Each joint has a 2.5 mm lap strip on one piece that slides along the inside of the next: dry-fit all four,
  then glue the joints (thick CA or epoxy on the strips and cut faces) on a flat surface. Pull the supports
  out of the strips' floor ledges first. `rock_base.stl` is the whole base, for reference.
- The servo leads enter through a pointed 10 x 14 mm hole in each leg pad, just beside the hip pod's
  plate (`WIRE_HOLE`). Feed the plugs in one at a time before bolting the hip pod on.
- Print the lid dome-up with tree supports inside.

### Colours (checkerboard)

Each printer has its own filament colour: call them **A** (AD5M) and **B** (A1 mini). The body is A.
Each leg is two-tone: a **top** (hip pod + coxa) and a **bottom** (femur + tibia), in opposite colours.
Diagonal legs match, so the two trot pairs look alike and neighbouring legs are inverted.

| Leg | Top (hip pod + coxa) | Bottom (femur + tibia) |
|---|---|---|
| Front-left  | B | A |
| Rear-right  | B | A |
| Front-right | A | B |
| Rear-left   | A | B |

Each printer therefore makes one full set of leg parts per two legs: the A1 mini prints
`gcode/a1mini/M1`–`M3` twice, and the AD5M prints `gcode/L1_leg_set` twice.
