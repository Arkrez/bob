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
- **Pi converter:** check that it accepts 12 V in. It currently runs from the 3S pack (9 V minimum in).
- **Energy:** about 200 Wh, against 24 Wh for the 3S 2200 LiPo, so roughly 8× the run time if the servos could carry it.

## Onboard mount (2026-12-07)

Devon wants the pack carried, not tethered, and easy to pull for charging.

**Where it can go:**

| | Verdict |
|---|---|
| Inside | Doesn't fit. The pack is 195 × 148 × 82 mm and the base half of the shell is 248 × 227 mm with an 88 mm split, with the electronics in the front half and the power bay (about 110 mm long) in the back. |
| On top | Possible but worse. The lidar is the highest point and he lands on it when he flips, so the pack would have to carry the lidar on a mast. The centre of mass would rise ~60 mm, so he tips more easily and self-righting stops working. |
| **Underneath (chosen)** | Lowest centre of mass, nothing on the lid changes, and the legs stay clear (feet outside \|x\| > 0.19 m, \|y\| > 0.15 m). |

**How it comes off:** `cad/rocky_bob/ego_mount.py` makes a printable cradle (`stl/ego_cradle.stl`, about 75 g in PETG). Its top bolts under the flat floor with 4 × M4 (drill the floor using the cradle as a template). The third-party EGO 56 V dock screws up into the cradle's cross slots, which take most dock hole patterns. Measure yours before printing. The dock faces backward, so:

1. Slide the pack in from the back until the dock's latch clicks. A small lip at the front end stops it.
2. To charge, press the pack's release button and slide it out backward, between the rear legs. There's 32 mm of room each side of the pack at the rear hip pods.
3. As a backup to the latch, a 25 mm velcro strap goes through the four strap slots and around the pack.

**No dock to buy:** `ego_adapter.py` makes a version of the cradle with the EGO rails, latch pocket and two brass-blade terminals printed in (`stl/ego_cradle_dock.stl`, ~105 g). Its interface dimensions are estimates until measured on a real pack: see [EGO_ADAPTER.md](EGO_ADAPTER.md) and print the fit coupon first.

The pack's power leads come up through the floor into the power bay where the LiPo was: fuse, low-voltage cutoff, breaker, buck.

**In the sim:** `rl/rocky_bob_ego.xml` (written by `ego_eval.py`) has the pack, dock and cradle as one 2.17 kg box centred under the centre of mass (x = −5 mm). It's a collision box too, so the pack touching the ground ends a training episode the same way the belly does. The LiPo, the only pack inside, is removed with its mass and its own inertia. The weighed cradle is 75 g against the 120 g in the model, which leaves room for screws and the strap.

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

## Overnight retraining with the pack onboard (2026-12-07)

Training with the full 4.0 Ah pack (5.18 kg) at the real 6 V servo strength: `rl/ego_train.py` (settings and the reasons for each are in its header). Scored with `rl/ego_score.py`: randomised physics, 6 seeds per test, servos at 6 V.

| Full 4.0 Ah pack | fwd 0.15 m/s: speed / falls / stall % / CoT | fwd 0.30: speed / falls / stall % / CoT | turn 0.4 rad/s | rough + shoves: falls |
|---|---|---|---|---|
| `rocky_walk.npz` (current walker) | 0.128 / 1 of 6 / 21.5 / 0.80 | 0.082 / 1 of 6 / 23.9 / 1.35 | 0.32 | 0 of 6 |
| **`rocky_walk_ego.npz`** (Mac ego_m2, 121M) | **0.283 / 0 / 5.5 / 0.19** | **0.349 / 0 / 7.3 / 0.19** | **0.38** | **0 of 6** |
| `rocky_walk_ego_fast.npz` (Mac ego_m2, 62M) | 0.306 / 0 / 8.0 / 0.27 | 0.363 / 0 / 7.8 / 0.24 | 0.40 | 0 of 6 |
| `rocky_walk_ego_turny.npz` (Mac ego_m3, 223M: 150M more steps from the champion) | 0.232 / 0 / 5.0 / 0.23 | 0.306 / 0 / 5.4 / 0.20 | 0.54 | 0 of 6 |
| Windows ego_a6, 26M (runner-up run) | 0.202 / 0 / 9.3 / 0.43 | 0.262 / 0 / 7.1 / 0.33 | 0.28 | 0 of 6 |

| 2.5 Ah pack (1.27 kg, Bob 4.55 kg) | | | | |
|---|---|---|---|---|
| `rocky_walk.npz` | 0.216 / 0 / 14.0 / 0.46 | 0.167 / 0 / 17.8 / 0.69 | 0.33 | 1 of 6 |
| `rocky_walk_ego.npz` (same champion) | 0.280 / 0 / 4.3 / 0.19 | 0.353 / 0 / 5.6 / 0.19 | 0.40 | 0 of 6 |

CoT is cost of transport (lower is better). The champion (Mac run ego_m2, 121M steps, trained at ~14,000 steps/s) is 2-4x as fast as the current walker carrying the same pack, at a quarter of the cost of transport and a quarter of the time at stall, turns nearly as asked, and didn't fall in any test. The same walker also does best with the lighter 2.5 Ah pack, so one policy covers both. The servos still reach their 6 V limit in bursts (95th-percentile torque at the limit), so expect them to run warm; check servo temperature on the first real walks.

What made training work (each in `ego_train.py`): small exploration noise (0.03), eased torque penalties with a larger alive bonus (otherwise falling at once scored best), paying for the share of the commanded speed reached at walking speeds, and no "steady"/"smooth_ride" rewards (they paid for standing still, and every run froze until they were off).
