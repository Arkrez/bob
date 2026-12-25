# Walking the pocket crab

Simulation, training and battery test for the 6-inch crab in [`cad/crab`](../../cad/crab/README.md). It is separate from
Bob and shares no code with him. Nothing here has run on a real robot.

A fixed footstep plan (`kin.py`) trots the crab: opposite corners step together. A small network trained with PPO corrects
all 12 leg joints 50 times a second. The network sees only the IMU and the servos' own positions and speeds.

The six-legged version and its policy are in commit 724545d, the four-legged one with upright claws is in
278c193, and the one before the restyle is in 6de733b. The
walking policy was trained with the upright claws and scored again here on the restyled crab: it did not need retraining.

## Results: walking

8 million practice steps, scored by `eval.py` on soil it had not trained on: clods and swells of a few centimetres, slopes up
to 10 degrees, random bumps, worn servos, and 0 to 160 g in the claws.

| | Six legs, trained (724545d) | Four legs, plan alone | Four legs, trained |
|---|---|---|---|
| Falls (8 commands x 48 robots) | 0 | 0 | 0 |
| Forward speed, asked 0.10 m/s | 0.090 m/s | 0.088 m/s | 0.080 m/s |
| Sideways speed | 0.10 to 0.12, asked 0.12 | 0.09, asked 0.10 | 0.084 to 0.091, asked 0.10 |
| Whole-robot power, average of the moving tests | 34.2 W | 29.0 W | 26.1 W |
| Walking non-stop on 80% of a 54 Wh pack | 1.26 h | 1.49 h | **1.65 h** |
| An hour of wandering (60 one-minute walks): energy used, of 43 Wh usable | 27.5 Wh | 23.7 Wh | **21.4 Wh** |
| Distance in that hour | 174 m | 134 m | 130 m |
| Body lean, forward | 2.5 deg | 3.5 deg | 4.1 deg |

The two are not a like-for-like race: the four-legged crab was asked for slightly lower top speeds. It covers about a quarter
less ground in the hour and rocks more. With two feet in the air at a time, it also has less in hand if a foot slips or a leg
fails. The trained policy wastes power standing still (13.7 W against 11.2 W), so switch it off when the crab is parked. The
arm servos are counted as switched on but still. The energy of the grabbing itself is not included.

## Results: grabbing

Nothing is learned here. `grab.py` works out the reach from where the thing is, as the camera would have to tell it. The crab squats 12 mm
and shifts its body up to 20 mm over its feet, so that the claw always meets the ground at the same angle. Each
row is 48 tries on flat ground with random positions within reach and random friction. After a miss that the claw servo can
feel, it looks again and retries, up to three goes.

| Thing | Picked up and held |
|---|---|
| Stones 12 to 20 mm, 20 to 50 g | 192 of 192 |
| Balls 12 mm / 20 mm, 20 to 50 g | 92 of 96 / 96 of 96 |
| Sticks 60 mm long, 12 mm / 20 mm thick | 96 of 96 / **80 of 96** |
| 20 mm stone of 80 g / 120 g / 160 g | 48 / 48 / 46 of 48 |
| 20 mm stone, camera off by 4 mm / 6 mm | 48 / 46 of 48 |

All rows but the last assume the camera is off by about 2 mm. **No camera software exists yet**, so that is the main open
question. Lifting more than about 75 g overworks the arm servos if it goes on for long, even though the simulator can do it.
In 3D Builds' own simulator, where the crab grabs without shifting its body, the claw also held a 20 mm ball through a walk and
a spin from a patch of spots about 5 mm across. Spots 5 to 10 mm too far out failed, so expect to tune the grab depth on the real
one.

## What could make the real one differ

- **Servo heat.** The servo is [rated for 10 kg.cm](https://www.feetechrc.com/525603.html) continuously. Over the hour the
  hardest-working one averages about 9 (rms), and 11 to 14 during a constant walk forward or sideways. Scuttle in short bursts,
  and watch the temperature each servo reports.
- The servo model uses the maker's 12 V figures: 30 kg.cm and 2.7 A stalled, 45 rpm, 180 mA with no load.
- Assumed and not measured: 0.3 W for each servo's electronics, 3.5 W for the computer, camera and converter.
- The hour is 60 separate walks added up. It does not model the pack sagging as it empties or the servos warming up.
- Soil is a firm bumpy surface. Loose dirt, mulch, wet ground and plants to push through are not modelled.

## Use

    pip install "mujoco>=3.2" stable-baselines3 torch
    python eval.py policies/crab_walk.npz                    # the table above, about 2 minutes
    python render.py crab.mp4 policies/crab_walk.npz         # video, needs EGL or MUJOCO_GL=osmesa
    python grab.py --tries 48                                # the grabbing table, under a minute
    python grab.py --video grab.mp4                          # picks up two stones and drops them in a tray
    python train.py --name mine --steps 15e6

`model.py` holds the robot, `env.py` the garden and rewards, `links.py` turns the CAD into masses and meshes.
