# Printed EGO 56 V adapter

A one-piece printed cradle that takes the EGO pack directly, so you don't need to buy a dock adapter. It bolts under Bob's floor where `ego_cradle.stl` would go. Two hooked rails catch the grooves on the pack's top, a pocket takes the pack's spring latch, and two brass blades in a front terminal block slide into the pack's + and − slots.

| File | What |
| --- | --- |
| `ego_adapter.py` | The parametric source. Every interface dimension is in its `MEASURE` block. |
| `stl/ego_fit_coupon.stl` | The front 60 mm of the part: rails, terminal block, blade slots. **Print this first.** |
| `stl/ego_cradle_dock.stl` | The full part: 211 × 104 × 28 mm, about 105 g in PETG. |
| `docs/ego_adapter_measure.png` | Which pack measurement is which letter. |

![measurements](ego_adapter_measure.png)

## How confident the fit is

**The overall layout is solid, but the interface numbers are unverified until you measure your pack.**

- **Confirmed by existing open builds:** EGO 56 V packs share one mount across all sizes. DIY adapters work with just two flat metal blades in the pack's outer + and − slots. Land-Surf's Onewheel mount uses 1 mm steel plates, and an XT60 remix of it uses 52.5 × 22.5 mm sheet plates. The middle signal slots can stay empty. Bought two-wire docks work the same way. Builders print in PETG or TPU and say it takes hand-fitting.
- **Not published anywhere I could find:** the rail and groove profile, the terminal slot spacing and depth, and where the latch sits. EGO publishes no drawing. The open models don't list dimensions, and their files are behind a Thingiverse login or a bot check, so I couldn't measure them. **All of A–K in `MEASURE` are estimates.** Expect the first coupon not to fit.
- Once you've measured and the coupon slides on, latches the blades and feels snug, the full part should fit too. It's the same code with a longer plate.

## Measuring (calipers, about 10 minutes)

Measure with the pack's top face up, and look at the end where the terminals are.

| Letter | Measure | `MEASURE` name |
| --- | --- | --- |
| A | Width across the raised tongue, at the grooves | `TONGUE_W` |
| B | How far each side groove cuts into the tongue | `GROOVE_DEPTH` |
| C | From the tongue's top face down to the groove's upper wall | `GROOVE_TOP` |
| D | Groove height | `GROOVE_H` |
| E | From the pack's centreline to the middle of each outer (+/−) slot | `TERM_Y` |
| F | From the tongue's top face down to the middle of the slots | `TERM_Z` |
| G | Slot opening height | `SLOT_H` |
| H | How far a blade can go into a slot before it hits something | `SLOT_DEPTH` |
| J | From the pack's front face back to the front edge of the latch tooth | `LATCH_X` |
| K | Latch tooth width and length | `LATCH_W`, `LATCH_L` |

Also check the gap between the spring contacts inside a slot. The blade has to be at least that thick to make good contact. 0.8 mm brass is the easy hobby-store size and 1 mm is better. Set `BLADE_T` to match.

If the pack's shape doesn't match the drawing (for example, if it has rails sticking out instead of grooves cut in), send me a photo of the end and the side and I'll redo the rail profile.

Then run `python ego_adapter.py`. It prints the blade strip size and where to drill its hole.

## Print

- **Material and settings:** PETG, plate face down on the bed, 4 walls, 40 % gyroid. Use supports under the rail lips only, or set `LIP_SUPPORT_FREE = True`. Print the coupon at 15 % infill, which is about 30 g.
- **Coupon check:**
  - The pack slides on with no wobble.
  - The pack stops against the block.
  - The blades go into the slots (fit them for this test).
- **If it's tight or loose:** change `CLR`, which is the clearance on each side (default 0.3).

## Assembly

1. **Blades:** cut two brass strips to the length the script prints (30 mm with the default values). Drill a 3.4 mm hole where it says and deburr all the edges.
2. **Fit the blades:** push each strip into its slot from the pack side, until its tab shows in the solder pocket and the hole lines up. Lock it with an **M3 × 16** screw down from the top face. The screw self-taps into the plastic below the blade.
3. **Leads:** solder a red 12 AWG silicone lead to the + tab and a black one to the − tab. Use the pack's own markings to tell which slot is which. Cover each joint with heat-shrink.
4. **Route the leads:** press each lead into its own channel in the top face. The two pinch points grip the insulation, so a tug on the lead doesn't reach the joint. The channels end at x = −40 mm.
5. **Floor:** drill a 14 mm hole in Bob's floor above the channel ends, into the power bay. Drill the four M4 holes using the part as a template.
6. **Bolt it up:** use 4 × **M4 × 16 countersunk** screws from below so the heads sit flush (the pack slides over them), with nylocs inside. The floor now closes the pockets and channels, so the live joints are enclosed.
7. **Check before anything is connected:** slide the pack in until the latch clicks. You should read 50–58 V across the leads, with red positive. Then wire the leads into the power path in `EGO_POWER.md`: fuse, low-voltage cutoff, breaker, buck.
8. **Strap:** a 25 mm velcro strap through the two slots and around the back half of the pack backs up the latch.

**Safety:**
- The blades are live whenever a pack is in. They connect straight to the cells, with no cutoff inside the pack.
- Only insert the pack after step 7's wiring is insulated.
- Keep the fuse as close to the adapter as the power bay allows.
- On this side Bob draws only 2–4 A. The 0.8 mm brass blades and 12 AWG leads have a lot of headroom, so heat is not a concern.

## What to buy

This replaces only the dock adapter (item 1 on the EGO shopping list). The fuse, low-voltage cutoff, breaker and buck are all still needed.

| Part | Qty | Notes |
| --- | --- | --- |
| Brass strip, 1/4" × 0.032" (6.35 × 0.8 mm), or 1 mm brass/copper sheet | 1 pack | About $5 at a hobby store or Amazon (K&S brand is the usual one). Steel works too (Land-Surf used it), but brass conducts better and is easier to cut. |
| Silicone wire, 12 AWG, red + black | 1 m each | 10 AWG won't fit the 4.8 mm channels. 12 AWG is plenty for 4 A. |
| M3 × 16 socket head | 2 | Blade locks |
| M4 × 16 countersunk + M4 nyloc | 4 | Floor bolts (replaces the cap-head M4s on the old cradle list) |
| Heat-shrink, 6 mm | some | |
| 25 mm velcro strap | 1 | Already on the list |

That's about $10 instead of a $25–40 dock. You'll also need calipers, a drill with a 3.4 mm bit, and a soldering iron with enough heat for 12 AWG.

## Sources

- [Land-Surf EGO battery mount for Onewheel](https://www.thingiverse.com/thing:2949738): 1 mm steel terminal plates bolted to ring lugs, 12 AWG, and the claim that every EGO pack shares one mount.
- [Ego battery adapter to XT60](https://stlfinder.com/model/ego-battery-adapter-to-xt60-Y8iI9qM2/4111327): 52.5 × 22.5 mm sheet-metal plates and 12 AWG leads.
- [EGO 56 V battery mount for e-bike](https://www.stlfinder.com/model/ego-56v-battery-mount-for-e-bike-or-other-project-WSMpJlZo/2271593): thin stainless contacts, + and − at the ends of the terminal row, and a printed locking tab.
- [Printables EGO battery mount](https://www.printables.com/model/582275-ego-battery-mount): a 2° lead-in bevel, PETG, printed on its side.
