# EGO 56 V pack on Rocky-Bob: design and sim check (2026-12-06)

Render: `ego_preview.png`. Sim model: `rl/rocky_bob_ego.xml`, written by `rl/ego_eval.py` (rerun to reproduce).

## Mount

The pack (195 × 148 × 82 mm, 1.9 kg) can't fit inside the shell, so it goes under the belly:

- **Dock:** a third-party EGO 56 V adapter or dock (the 10 AWG power-wheels style), on a printed cradle screwed to the flat floor.
- **Placement:** long axis fore-aft, centred under the COM (x = −5 mm).
- **Clearances:**
  - Feet stay outside |x| > 0.19 m and |y| > 0.15 m, so the legs never reach the pack.
  - The pack sits behind the ToF nose sensor. Every ToF beam points forward, so none can hit it.
- **Ground clearance:** 97 mm under the pack when standing, about 77 mm at the lowest point of a walk cycle. That's fine on flat ground, but he can no longer belly-climb ledges.

## Power path

EGO + / − → adapter → **30 A fuse** → **60 V-rated low-voltage cutoff set to ~45 V** (the pack's terminals connect straight to the cells, and the pack does not cut output when low) → **60 V DC breaker / switch** → **48→12 V buck, 36–72 V in, 20 A** → existing UBEC (6 V servos) and Pi converter.

- **Buck input rating:** a full 14S pack should be near 58.8 V (not confirmed by EGO), so a "60 V max" buck has no headroom. Buy a 72 V-input one.
- **Pi converter:** check that it accepts 12 V in. It currently runs from a 2S pack.
- **Energy:** about 200 Wh, against 24 Wh for the 3S 2200 LiPo, so roughly 8× the run time if the servos could carry it.

## Mass

| | kg |
|---|---|
| Pack + dock + cradle | +2.17 |
| Fuse, LVC, breaker, buck, wiring (inside, where the LiPo was) | +0.43 |
| 3S LiPo removed | −0.14 |
| **Robot total** | **5.18** (was 2.72; ×1.9) |

## Sim results

Current walking policy, no retraining; 6 seeds per row.

| | LiPo, 7.4 V | EGO, 7.4 V | LiPo, 6.0 V (real) | EGO, 6.0 V (real) |
|---|---|---|---|---|
| Stand: hip-pitch mean torque | 0.43 N·m | 1.10 N·m | 0.45 | 1.12 (56 % of stall) |
| Walk, cmd 0.30 m/s: speed reached | 0.33 | 0.16 | 0.33 | 0.12 |
| Walk, cmd 0.30: falls | 0/6 | 0/6 | 0/6 | 2/6 |
| Walk, cmd 0.45: falls | 0/6 | 1/6 | 0/6 | 3/6 |
| Time servos pinned at stall (walking) | ≤0.4 % | 10–13 % | ≤1.8 % | 17–19 % |
| Rough ground + shoves: falls | 0/6 | 0/6 | 0/6 | 4/6 |

## Verdict

**Electrically yes; mechanically no, with the current servos.**

- At the real 6 V, Bob with the EGO pack:
  - walks at about a third of his normal speed;
  - falls in about half of the walks;
  - holds the servos at stall about 18 % of the time, which overheats hobby servos.
- **Options, best first:**
  1. Use the EGO as a tethered bench supply: it sits on the floor and a cable runs to Bob.
  2. Use a lighter onboard pack.
  3. Run the servos at 7.4 V and retrain with the mass. Still marginal, at 10 %+ stall.
  4. Use stronger servos. That is a hardware change: ask first.
