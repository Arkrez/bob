# Walking the pocket crab

Simulation, training and battery test for the 6-inch crab in [`cad/crab`](../../cad/crab/README.md). It is separate from
Bob and shares no code with him. Nothing here has run on a real robot.

A fixed tripod footstep plan (`kin.py`) moves the legs, and a small network trained with PPO corrects all 18 joints 50 times
a second. The network sees only the IMU and the servos' own positions and speeds.

## Results: walking

20 million practice steps, the last 9 million with the arms fitted, scored by `eval.py` on soil it had not trained on: clods
and swells of a few centimetres, slopes up to 10 degrees, random bumps, worn servos, and 0 to 160 g in the claws.

| | Plan alone | Trained |
|---|---|---|
| Falls (8 commands x 48 robots) | 0 | 0 |
| Forward speed, asked 0.10 m/s | 0.090 m/s | 0.090 m/s |
| Sideways speed, asked 0.12 m/s | 0.11 m/s | 0.10 to 0.12 m/s |
| Whole-robot power, average of the moving tests | 38.3 W | 34.2 W |
| Walking non-stop on 80% of a 54 Wh pack | 1.13 h | **1.26 h** |
| Same, sideways only (the thirstiest) | 1.0 h | 1.1 h |
| An hour of wandering (60 one-minute walks): energy used, of 43 Wh usable | 30.2 Wh | **27.5 Wh** |
| Body lean, forward | 1.8 deg | 2.5 deg |

The plan already walks without falling, so training mainly saves battery, about 9 to 11%. It leans slightly more, and it
wastes power standing still (17.1 W against 13.6 W), so switch it off when the crab is parked. The arm servos are counted
as switched on but still. The energy of the grabbing itself is not included.

## Results: grabbing

Nothing is learned here. `grab.py` works out the reach from where the thing is, as the camera would have to tell it. Each
row is 48 tries on flat ground with random positions within reach and random friction. After a miss that the claw servo can
feel, it looks again and retries, up to three goes.

| Thing | Picked up and held |
|---|---|
| Stones 12 to 20 mm, 20 to 50 g | 191 of 192 |
| Balls 12 mm / 20 mm, 20 to 50 g | 95 of 96 / 87 of 96 |
| Sticks 60 mm long, 12 mm / 20 mm thick | 92 of 96 / **61 of 96** |
| 20 mm stone of 80 g / 120 g / 160 g | 48 / 47 / 40 of 48 |
| 20 mm stone, camera off by 4 mm / 6 mm | 47 / 42 of 48 |

All rows but the last assume the camera is off by about 2 mm. **No camera software exists yet**, so that is the main open
question. Lifting more than about 75 g overworks the arm servos if it goes on for long, even though the simulator can do it.
In 3D Builds' own simulator the claw also held a 20 mm ball through a walk and a spin, but it liked the ball about 9 mm
nearer the tips than MuJoCo does, so expect to tune the grab depth on the real one.

## What could make the real one differ

- **Servo heat.** The servo is [rated for 10 kg.cm](https://www.feetechrc.com/525603.html) continuously. Over the hour the
  hardest-working one averages about 10.5 (rms), and about 16 during a constant sideways scuttle. Scuttle in short bursts,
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
The first 11 million steps were trained with servo friction set at about half the maker's figure. The table uses the full figure.
