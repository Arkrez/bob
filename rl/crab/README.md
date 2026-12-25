# Walking the pocket crab

Simulation, training and battery test for the 6-inch crab in [`cad/crab`](../../cad/crab/README.md). It is separate from
Bob and shares no code with him. Nothing here has run on a real robot.

A fixed tripod footstep plan (`kin.py`) moves the legs, and a small network trained with PPO corrects all 18 joints 50 times
a second. The network sees only the IMU and the servos' own positions and speeds.

## Results

11 million practice steps, scored by `eval.py` on soil it had not trained on: clods and swells of a few centimetres, slopes
up to 10 degrees, random bumps, worn servos, and 0 to 200 g of tool on the front.

| | Plan alone | Trained |
|---|---|---|
| Falls (8 commands x 48 robots) | 0 | 0 |
| Forward speed, asked 0.10 m/s | 0.090 m/s | 0.092 m/s |
| Sideways speed, asked 0.12 m/s | 0.11 m/s | 0.10 to 0.12 m/s |
| Whole-robot power, average of the moving tests | 35.6 W | 32.8 W |
| Walking non-stop on 80% of a 54 Wh pack | 1.21 h | **1.32 h** |
| Same, sideways only (the thirstiest) | 1.1 h | 1.16 h |
| An hour of wandering (60 one-minute walks): energy used, of 43 Wh usable | 28.9 Wh | **27.2 Wh** |
| Body lean, forward | 1.8 deg | 2.0 deg |

The plan already walks without falling, so training mainly saves battery, about 8%. It leans slightly more, and it wastes
power standing still (14.5 W against 10.7 W), so switch it off when the crab is parked.

## What could make the real one differ

- **Servo heat.** The servo is [rated for 10 kg.cm](https://www.feetechrc.com/525603.html) continuously. Over the hour the
  hardest-working one averages about 11 (rms), and about 17 during a constant sideways scuttle. Scuttle in short bursts,
  and watch the temperature each servo reports.
- The servo model uses the maker's 12 V figures: 30 kg.cm and 2.7 A stalled, 45 rpm, 180 mA with no load.
- Assumed and not measured: 0.3 W for each servo's electronics, 3.5 W for the computer, camera and converter.
- The hour is 60 separate walks added up. It does not model the pack sagging as it empties or the servos warming up.
- Soil is a firm bumpy surface. Loose dirt, mulch, wet ground and plants to push through are not modelled.

## Use

    pip install "mujoco>=3.2" stable-baselines3 torch
    python eval.py policies/crab_walk.npz                    # the table above, about 2 minutes
    python render.py crab.mp4 policies/crab_walk.npz         # video, needs EGL or MUJOCO_GL=osmesa
    python train.py --name mine --steps 15e6

`model.py` holds the robot, `env.py` the garden and rewards, `links.py` turns the CAD into masses and meshes.
The shipped policy was trained with servo friction set at about half the maker's figure. The table uses the full figure.
