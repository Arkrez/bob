# Bob V3 simulation and training

MuJoCo model built straight from the CAD's masses and dimensions (`cad/bob_v3`). A classical layer plans the footsteps and holds the tool still while the body moves. The trained policy adds a correction to all 24 joints, 50 times a second.

    python ../../cad/bob_v3/build.py                      # masses and meshes
    python poses.py                                       # tool poses both arms can reach
    python train.py --name crab --steps 20e6              # --resume carries on
    python eval.py policies/crab_tools.npz --robots 12
    python lengths.py policies/crab_tools.npz             # tool lengths it never trained on
    python render.py clip trimmer out.mp4 policies/crab_tools.npz

Packages: the ones in `rl/requirements.txt`.

## Results

`policies/crab_tools.npz`, 16.5M steps: 5M on an earlier build with weaker leg motors, 11.5M on this one. Scored on 12 unseen lawns per tool, 20 s each, with bumps up to about 40 mm, slopes to 12°, shoves, and working loads on the tool. Tool-end error is the distance between where the tool's end is and where it was asked to be.

| Tool | Falls, untrained / trained | Tool-end error, untrained | Tool-end error, trained | Speed error (m/s), untrained / trained |
|---|---|---|---|---|
| None | 0 / 0 of 12 | | | 0.044 / 0.043 |
| String trimmer | 0 / 0 | 5.6 cm | 1.7 cm | 0.042 / 0.039 |
| Blower | 0 / 0 | 1.1 cm | 1.0 cm | 0.031 / 0.035 |
| Hedge trimmer | 0 / 0 | 3.1 cm | 1.4 cm | 0.036 / 0.035 |
| Pole saw | 0 / 0 | 7.1 cm | 2.1 cm | 0.054 / 0.040 |
| Mower | 0 / 0 | | | 0.032 / 0.045 |

"Untrained" is the classical layer alone. Training makes the tool steadier. It does not make walking better, it is worse with the mower, and it works the leg lift motors harder (about 29 N·m rms on the worst leg against 26; the RS04 is rated for 40).

Never trained on: a 20 in and a 30 in hedge trimmer (1.1 and 1.4 cm error) and the pole saw run out to 2.92 m (2.2 cm, reaching 2.4 m). No falls in 8 runs each.

## What the simulation leaves out

- **Limbs pass through each other.** `eval.py` measures the gap instead. Arm and front leg overlap by up to 33 mm at rare moments. In a separate check it was 0.4 % of samples with the trimmer and none with the other tools. A real robot needs a guard for this.
- **Motor limits.** Peak torque is capped, but not the drop in torque with speed, heat, or battery sag. Arm yaw and knee motors do reach their peaks.
- **The ground.** It is hard and grippy (friction 0.55 to 1.0). Feet do not sink into wet lawn.
- **Tools.** They are rigid sticks with a load on the end. Nothing is cut. The claws are already holding the tool: picking up, trigger pulling and mower turns at the end of a row are not modelled.
- **Sensing.** The policy sees the true tool position and ground tilt. The real robot has to work those out from joint angles.
