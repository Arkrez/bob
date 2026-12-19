# Stronger hip-yaw joint (hip pod → coxa), designed against a stress test

> **Current part (2026-12-17):** Bob keeps the stock hip pod (already printed) and uses the stronger
> **`yaw_oldpod/coxa.stl`** ("coxa v2"), which `build.py` also copies to `stl/coxa.stl`. It runs on a 4 mm shoulder
> screw with an M3 thread into the stock pod's trapped nut, has the glove-fit servo-arm slot (0.4 mm fit after the
> 2026-12-16 test print) and the 1 mm longer ear slot. The redesigned hip pod with the 625 bearing or 6 mm journal
> (below) was not used, so its files were removed; `python yaw_variants.py bearing journal` regenerates them.

`fea/` holds a small finite-element stress test (gmsh + scikit-fem, quadratic tets, PLA E = 3.5 GPa). It
matched a hand-calculated cantilever to within 1 % on deflection. Its stress readings are element averages, so they
run about 10 % low at a surface. `fea/yaw_test.py` loads the hip-yaw joint the way the leg does, and
`fea/report.py` runs every design and writes `fea/out/results.csv`.

**Loads:** foot forces at the standing pose, with Bob at 2.72 kg (from the URDF).
- walk: 1 × body weight upward (two-leg support × 2 for dynamics)
- side: walk + 0.5 × weight sideways
- fall: 3 × weight upward

The femur's load enters the coxa through the hip-pitch servo case. The coxa is held where the yaw servo holds it,
and its reactions are fed back into the hip pod, which is held on its mounting plate.

## What it found on the stock parts

The stock idler is an M3 in a 3.4 mm hole, so the coxa effectively hangs on the yaw servo's spline.

| design | case | coxa peak (MPa) | across layers (MPa) | hip pod (MPa) | spline bending (N·m) |
| --- | --- | --- | --- | --- | --- |
| stock | walk | 15.1 | 4.2 | 4.2 | 4.0 |
| stock | side | 16.0 | 5.0 | 5.9 | 5.2 |
| stock | fall | **45.4** | 12.5 | 12.5 | **12.0** |
| redesign (bearing) | walk | 2.1 | 1.3 | 2.6 | 1.2 |
| redesign (bearing) | side | 4.1 | 3.2 | 6.1 | 1.8 |
| redesign (bearing) | fall | 6.3 | 4.0 | 7.7 | 3.7 |
| redesign (journal) | fall | 6.4 | 4.0 | 7.6 | 4.0 |

The stock hot spot is the root of the coxa's top cheek, where the 5 mm plate meets the web (`yaw_stress.png`).
It reaches 15–20 MPa on every step. PLA yields near 50 MPa, and its fatigue limit is far lower, so it cracks
there over time or snaps in a hard landing. The spline also bends at 4–12 N·m, which is hard on the servo.

If the stock M3 idler does take up its slop, the coxa drops to about 3 MPa. But the 3 mm screw then bears up to
170 N on 5 mm of PLA (about 11 MPa), which ovals the hole and brings the slop back.

## Redesign (`yaw_variants.py`)

1. **Real bottom support:** the hip pod floor is 8 mm thicker and holds an M5 nut. The coxa's bottom cheek
   carries a 625-2RS bearing (`yaw_bearing`) or runs on a 6 mm shoulder bolt (`yaw_journal`). This uses the same
   hardware as hip-pitch options A and B.
2. **Tapered top cheek:** 9 mm thick at the axis, rising to 15 mm at the web, and 40 mm wide (stock: 5 and 32).
   The prints have no overhangs.
3. **Captured servo arm:** 5 mm ribs round its sides and tip with a 0.15 mm fit. The arm screws sit in
   counterbores, so the same M3 × 12 still reach 6 mm into the arm.
4. **Lightening window through the web,** where the test showed almost no stress. It takes the redesign from
   +93 cm³ back down to +17 cm³.

Result: the coxa's peak stress is 7× lower (15 → 2 MPa walking, 45 → 6 MPa in a fall), and the spline bending is
3× lower. The cost is about +16 g per leg: coxa 76 → 85 g, hip pod 18 → 24 g at the sim infill.

The coxa also has the hip-pitch changes (thick floor with M5 nut), so it pairs with femur A or B from
`README.md`. **It replaces `coxa_A_or_B.stl`.** Hip-yaw ±85° was checked with no collisions.

## Files for the redesigned pod (not in the repo any more; regenerate with `yaw_variants.py bearing journal`)

- `hip_pod.stl`: same in both. Prints standing on its plate, as before.
- `coxa.stl`: prints thick-floor side down. The web window is vertical, so it needs no supports.
- Hardware per leg for the yaw joint: one 625-2RS bearing, an M5 × 16 button head, an M5 nut and 2 M5 washers
  (bearing version), or an ISO 7379 6 × 8 shoulder bolt and an M5 nut (journal version).
  Arm screws: 2 × M3 × 12. Tab bolts and nuts are as before (the shaft-end nuts sit at the top of hex tunnels).

## Limits of the test

- It is linear and static, and treats the plastic as solid and isotropic. Layer lines are checked separately as
  stress across the layers.
- Supports are idealised, and stresses right at screw holes and contact faces are left out.
- Use the numbers to compare designs, not as an exact safety factor.

## 2026-12-15: glove-fit arm slot (bearing coxa chosen)

The yaw arm slot is now as deep as the arm is thick (6 mm), so the whole arm sits inside the top cheek with a
0.15 mm fit round its sides and round tip. It stays open at the hub end, so you can still reach the clamp screw.
Assembly: put the arm in the slot and fit one M3 × 12 (outer hole) into the arm's thread, then push the coxa and
arm down onto the spline together and tighten the clamp.

The stress test is unchanged (2.1 / 6.4 MPa walk / fall), because it already modelled the arm as fully held.
What the glove adds is no rocking about the single screw. `coxa_bearing_x2_plate.stl` puts two coxas on one bed
(147 × 172 mm).
