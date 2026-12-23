# Bob V3: crab body for lawn work

![Bob V3 with every tool](docs/bob_v3_tools.png)

Six legs that stay on the ground, two claw arms, 24 RobStride actuators, one EGO 56 V pack. About 44 kg empty, 49 kg with a hand tool.
**Nothing here has been built. All results are calculations and simulation.**

## Why two extra arms instead of using two legs

`sizing.py` balances both layouts with each tool held out front. Distance from the balance point to the edge of the feet, at the worst moment of a step:

| | trimmer | hedge trimmer | pole saw |
|---|---|---|---|
| Front two legs used as arms | −69 mm (tips over) | −69 mm | −76 mm |
| Six legs plus two arms | +129 mm | +129 mm | +122 mm |

## Design

- **One limb, eight times.** Legs and arms share the same coxa, femur, knuckle and 30 mm tube. An arm has a claw where a leg has a foot. The motor bolt patterns differ (table below).
- **Yaw axis in two bearings.** Bob V1 broke at the hip yaw joint. Here the axis runs in a 6808 in the top deck and a 6804 in the bottom deck, 104 mm apart, so the yaw motor carries twist only. Both ends of the femur are held on both sides too.
- **Vertical shins.** Knees sit above the body and the shin stands straight up, so the knee motors carry little when standing.
- **Ball grips.** Two printed balls clamp to each tool, either side of its balance point, and the claws close on them. The shaft can tilt 50° in the cup. A pin in one of eight grooves stops it rolling, and picks which way the tool faces. Three motors per arm are enough.
- **Pole saw worked side-on.** The pole lies across the front, so its tail clears the body and the load falls on the widest part of the stance.
- **Mower.** The claws hold the two side tubes of the handle about 0.5 m up.

| Joint | Legs | Arms | Why |
|---|---|---|---|
| Yaw | RobStride 02 (17 N·m peak, 6 rated) | RobStride 06 (36 / 11) | 15 N sideways at the trimmer head needs 20 N·m at the arm |
| Pitch | RobStride 04 (120 / 40) | RobStride 03 (60 / 20) | walking needs about 25 N·m rms; an RS03 is rated for 20 |
| Knee | RobStride 06 (36 / 11) | RobStride 06 | |

## Stress tests

![Stress in a fall](docs/stress.png)

`stress.py`, linear FEA on the CAD solids. Walking is 310 N up plus 60 N each way on one foot (1.4 × the worst three-feet-down load). A fall is 850 N up plus 150 N each way, 1.7 × the whole robot on one foot.

| Part | Walking, MPa | Fall, MPa | Limit (walking / fall) |
|---|---|---|---|
| Coxa | 76 | 201 | 97 / 276 (6061-T6 fatigue / yield) |
| Femur pair | 43 | 108 | 97 / 276 |
| Knuckle | 55 | 143 | 97 / 276 |
| Top deck | 37 | 101 | 97 / 276 |
| Bottom deck | 22 | 61 | 97 / 276 |
| Claw block | 7 | 18 | 97 / 276 |
| Claw jaw (printed PETG-CF) | 3 | 8 | 25 (cautious, across layers) |

The first coxa failed: its 15 mm yaw shaft reached 368 MPa in a fall. It is now 20 mm. The weakest point is still the root of that shaft (1.4 × margin in a fall).
Not covered: bolts, bearings, the feet, buckling, impact and vibration from the tools. Bolted pieces are treated as one solid.

## Making it

- **Mill on the Carvera (360 × 240 × 140 mm), 6061:** coxa plate and lugs, femur plates, knuckles, claw blocks, deck quarters, splices. `sizing.py` checks that every one fits.
- **Print:** feet (TPU), claw jaws, tool balls, shell, eye stalks. Screws go into nuts or metal, never plastic.
- **Buy:** 24 actuators, 6805 / 6808 / 6804 bearings, 20 × 40 rail, 30 × 2 mm tube.
- **Cost:** actuators $5,674 at list price. About $7,000 all in, where the non-motor $1,300 is an estimate. No shipping, tax, packs or tools.

## Power and safety

- One EGO pack (7.5 Ah assumed) between the rails, sliding out at the back. Each tool keeps its own pack.
- The actuators accept 24–60 V. A full EGO pack should be near 58.8 V (14 cells, inferred, not published), which leaves about 1 V. Braking motors push voltage up, so a bleeder module on the bus is required, not optional. Measure a full pack first.
- A hardware e-stop has to cut motor power through a contactor and drop the tool triggers. Each trigger needs a powered squeezer that springs open when it loses power. That squeezer is not designed yet.
- Do not run a blade until the e-stop and trigger release have been tested. Blade tools stay in simulation until then.

## Before you cut metal

1. Buy one of each motor and measure its bolt circles. RS02, RS03 and RS04 patterns come from a reseller's page. The RS06 pattern is a guess. They are all in `params.py`.
2. Weigh each tool and find its balance point. Those, and the grip positions, are estimates.
3. Build one leg and load it to 220 N on the bench.

## Files

`params.py` (all numbers), `parts.py` (parts), `build.py` (STEP, STL, masses, simulation meshes), `sizing.py` (layout, torque, cost, Carvera fit), `stress.py` (FEA; `stress.json` holds results). The simulation is in `rl/v3`.

    pip install cadquery gmsh scikit-fem pypardiso
    python build.py && python sizing.py && python stress.py

## Sources

RobStride [02](https://aifitlab.com/products/robstride-02-motor), [03](https://cdn.shopify.com/s/files/1/0673/6848/5000/files/ROBSTRIDE_03_User_Manual.pdf), [04](https://rcdrone.top/products/robstride-04-qdd-120n-m-integrated-actuator-module-48v-9-1-ratio-dual-magnetic-encoder-ip52-700w-output), [06](https://openelab.io/blogs/learn/robstride06-qdd-36n-m-integrated-joint-motor-module-complete-guide), [prices](https://rcdrone.top/collections/robstride).
Tools: [trimmer 7.63 lb](https://egopowerplus.com/15-inch-string-trimmer-powerload-aluminum-st1511t), [blower 9.81 lb, 20.8 N](https://www.protoolreviews.com/tools/outdoor-equipment/ego-650-cfm-blower-lb6500/54065/), [hedge trimmer 10.5 lb](https://www.protoolreviews.com/ego-carbon-fiber-rail-hedge-trimmer-review/), [pole saw 9.37 lb](https://gardenpowerscout.com/ego-pole-saw-review/), [mower 69.5 lb (a reader comment)](https://toolguyd.com/review-ego-cordless-21-push-lawnmower-lm2101/), [packs](https://egopowerplus.com/media/productattach/b/a/ba1400t-ba2800t-ba4200t-ba5600t_ego_g3-battery_20-0302_manual.pdf).
Mower push force: [105 N mean, 138 N peak on a 35 kg mower](https://journals.nipes.org/index.php/jstrissue/article/download/2137/1277). [Carvera work area](https://www.makera.com/blogs/article/carvera-carvera-air-which-desktop-cnc-is-right-for-you).
