# Trained policies

Numpy-only (`policy.py`), for `ros_policy_node.py`, `play.py`, `watch.py`, the Webots bridge and the Pi. All walkers
use the 0.6 rad hip-yaw action scale (`spec.ACTION_SCALE`). Older walkers were removed from this folder in
December 2026; they are still in the git history if you need one.

| file | what it is |
| --- | --- |
| `rocky_walk.npz` | **Default walker** (round_w0030, 178M steps). Floor sensor, full servo range. Walks 0.30 m/s (top 0.36), turns about 0.76 rad/s, gets over 88% of the 3–5 cm stair test. Not yet over 7–10 cm steps or ledges. Used by the PS4 teleop, the Pi (`scripts/pi_walk.sh`) and the sim. |
| `strafe_w5_140M.npz` | **Strafe / backward candidate** (strafe_w5, 140M, trained on the Windows PC). Beats the default on every movement test: backward 138%, crab left 137% / right 103% of command, turn 0.64 rad/s, forward 0.30 m/s, stairs 75%. Not promoted to default yet. |
| `rocky_nav_lidar.npz` | Lidar navigator, run in hybrid mode (`nav_spec.HybridNavigator`): it drives while the target is in sight and the scripted search takes over when it's lost. Installed by `train_rounds.py`. |
| `rocky_nav.npz` | Camera-only turn-then-walk navigator. The scripted navigator (`--nav scripted`) is usually better. |
| `rocky_recover.npz` | Self-righting: gets back up after a fall on his back or side (83% of falls in `recover_eval.py`). |

To try one in Webots, from the repo root:

```bash
scripts/start_sim.sh --policy rl/policies/rocky_walk.npz
scripts/start_sim.sh --policy rl/policies/strafe_w5_140M.npz
```

How the walkers were trained and scored is in `../README.md`.
