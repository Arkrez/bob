# Stronger hip-pitch joint (coxa → femur)

Two alternatives to the stock joint, built by `joint_variants.py` (sections by `joint_render.py`). Nothing in
`leg.py`, the sim or the URDF changes until one is picked.

**What's wrong with the stock joint:** the femur hangs on the servo spline. On the far side the only support is an
M3 × 8 in a 3.4 mm plastic hole (0.2 mm of slop, threads riding on PLA), so any side load or twist on the leg
(strafing, turning, falls, self-righting) bends the femur about the spline and goes into the servo's output
bearing and the 5 mm horn cheek.

**Both options** turn the far side into a real second support, about 60 mm from the horn, so a side load becomes
a couple across that span and the spline is left with the torque:

- The coxa floor under the hip-pitch servo is 8 mm thicker and flat (still prints pocket-up, no supports). It
  holds an M5 nut in a side slot. **The same coxa works for A and B.**
- The shaft-end tab nuts now sit at the top of hex tunnels in that thicker floor (push them up with a screw).
  Same M3 × 30 bolts as before.
- The femur root gets a keel underneath, so it still prints flat on its idler cheek.
- No screw threads into plastic: the M5 goes into a nut, the horn screws into the aluminium arm.

| | Stock | A: bearing | B: shoulder-bolt journal |
| --- | --- | --- | --- |
| Far-side support | M3 in 3.4 mm hole, 5 mm cheek | 625-2RS ball bearing (5×16×5) on an M5 axle | 6 mm shoulder of an ISO 7379 bolt, in a 7.7 mm long bore |
| Plastic bearing area, far side | ~15 mm² (3 × 5) | ~80 mm² (16 × 5), steel balls inside | ~46 mm² (6 × 7.7) |
| Play | ~0.2 mm, grows as PLA wears | none | ~0.1 mm (ream to 6.0 mm) |
| Horn cheek | 5 mm, R16, 3 mm ribs | 7 mm, R18, 3 mm ribs (≈2× strength, 2.7× stiffness) | 8 mm, R19, 5 mm ribs + tip wall, 0.15 mm fit to the arm (≈2.6× strength, 4× stiffness) |
| Femur / coxa (at sim infill) | 83 / 76 g | 103 / 92 g | 107 / 92 g |
| Extra hardware per leg | – | 625-2RS, M5 × 16 button head, M5 nut, 2 × M5 washers (DIN 125, 1 mm) | M5 nut, ISO 7379 shoulder bolt 6 × 8 mm (M5 thread) |
| Horn screws | 2 × M3 × 10 | 2 × M3 × 12 | 2 × M3 × 14 |

Pick **A** for the strongest joint with no wear (best for self-righting and falls). Pick **B** if you'd rather not
buy bearings: it's simpler to assemble, and the tighter arm pocket also takes load off the two horn screws.
Both add about 37–40 g per leg (about 150 g for the robot), so the sim's masses should be rebuilt once one goes into `leg.py`.

## Files

`variants/A_bearing/` and `variants/B_journal/`: `coxa.stl` and `femur.stl` in print orientation (idler side
on the bed, pockets up), plus STEP in the leg frame. The two `coxa.stl` files are identical.

## Printing (AD5M)

- Coxa: flat on the thick floor, no supports.
- Femur: flat on the idler cheek. The knee end is now ~17 mm above the bed (it was 5.5 mm), so it needs
  supports under the knee flat, as before but taller.
- A: the bearing seat is 16.1 mm. If the 625 won't press in, open `BRG_SEAT` to 16.2; if it's loose, use 16.0
  or a drop of retaining compound.
- B: the 6.2 mm bore prints near 6.0. Ream it with a 6 mm drill so the shoulder turns freely, then grease it.

## Assembly

1. Drop the M5 nut into the side slot under the coxa's servo pocket. Fit the servo and tab bolts as before.
2. A only: press the bearing into the femur's idler cheek from the inside, until it stops on the lip.
3. Fit the arm to the spline and slide the femur onto the coxa as before.
4. A: put an M5 washer in the 1 mm gap between the bearing and the coxa (a dab of grease holds it). Then fit the
   M5 × 16 button head, with a washer, from outside through the bearing into the nut, and tighten. It clamps the
   bearing's inner ring to the coxa.
   B: screw the shoulder bolt in from outside until the shoulder seats on the coxa.
5. Fit the horn screws through the cheek into the arm.
