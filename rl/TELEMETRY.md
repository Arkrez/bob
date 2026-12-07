# Training telemetry: estimating training time on another machine

Written for people and AI models on other machines. The question it answers: "If I train a new Bob sim with this
repo's methods, how long will it take *here*?"

## What's recorded (all in `rl/telemetry/`, committed to git)

| file | one line per | key fields |
|---|---|---|
| `runs.jsonl` | training run (`train.py`, `nav_train.py`) | `task`, `steps`, `wall_s`, `steps_per_s`, `samples` ([seconds, cumulative steps] about every 1M steps), `collect_s` / `learn_s` (physics vs PPO update time; live runs only), `config`, `machine` |
| `rounds.jsonl` | `train_rounds.py` round | `task`, `wall_s` (training + scoring + cleanup), `outcome` (new champion / no improvement) |
| `bench.jsonl` | `telemetry.py bench` | the same fixed ~250k-step walker-training job, timed: `steps_per_s` |
| `TRAINING_TIMES.md` | (summary) | per machine and task: median steps/s, hours, minutes per 10M steps, round lengths |

- **Live vs backfilled:** `source: "live"` lines are recorded as runs finish (or are interrupted). `tensorboard-backfill` and `rounds-log-backfill` lines were rebuilt from older logs.
- **Active time, not wall time:** `steps_per_s` uses `active_s`, which leaves out time the machine was asleep or training was paused (`paused_s`). `wall_s` keeps the clock time. Live runs also log the 1-minute load average at each sample (`load_1min`).
- **Contended runs:** `contended: true` marks runs that shared the CPU with something heavy. Live runs get it automatically when the load average went over 1.5× the core count; old runs are flagged from notes made at the time, in `CONTENDED` in `telemetry.py`. For example, `walk_agile` and `walk_agile2` (late Nov 2026) ran at ~1,700 steps/s with Webots, the ROS container and the scorer open. The same configuration did ~5,000 steps/s in the stretches those were off. `report` keeps contended runs out of the speed medians.
- **Machine for old lines:** every backfilled line has `machine_assumed: true`. They are believed to have run on the Apple M2 Max, but that wasn't recorded at the time.
- **Privacy:** a machine is described by hardware and library versions only. No hostnames or user names are stored.

## How to estimate on a new machine

1. Set up the project as in `rl/README.md` (Setup).
2. Benchmark this machine. It takes about a minute, writes one line to `bench.jsonl`, and saves nothing else:

       .venv/bin/python telemetry.py bench

3. Get the estimate. It compares this machine's bench speed with the reference machine's bench, then scales the reference machine's real training history by that ratio:

       .venv/bin/python telemetry.py estimate

4. Commit `telemetry/bench.jsonl` (and later `runs.jsonl`) so the next reader sees your machine too. Then run `telemetry.py report` to refresh `TRAINING_TIMES.md`.

**Don't compare raw bench steps/s with training steps/s.** The bench trains a fresh policy on the hardest terrain, so it falls and resets more than a trained walker does. Only the ratio between machines is meaningful.

## How we train

These are the facts that decide the time:

- **Training is CPU only.**
  - PPO comes from stable-baselines3 and uses `device="cpu"`; the networks are small MLPs (256-256-128).
  - Physics is MuJoCo on CPU threads.
  - A GPU won't speed it up. Core count and single-core speed matter most.
  - On the M2 Max, physics was about 90 % of the bench time (`collect_s` vs `learn_s`).
- **Walker:**
  - Command: `train.py --batched --robots 96`, which runs 96 simulated robots in 6 processes × 2 physics threads.
  - Each PPO update uses 24,576 samples.
  - The terrain curriculum keeps making the ground harder: stairs, ledges, shoves.
  - Steps/s falls as the curriculum gets harder, which explains the wide 10–90 % range in the report.
- **New walker from scratch:** see the walker section of `TRAINING_TIMES.md`.
  - It took on the order of 100 h of M2 Max training in total.
  - That was spread over many runs from 2026-10-22, then automated `train_rounds.py` rounds.
  - The current champion's counter shows the cumulative steps along its lineage, e.g. "178M".
  - A first walker that can walk at all comes much earlier, after tens of millions of steps.
  - Most of the hours went into robustness: turning, stairs, the floor sensor, shoves.
- **Improvement rounds:** `train_rounds.py` alternates three kinds of round:
  - Walker rounds: 10M steps each, then scoring.
  - Self-righting rounds: 5M steps each, every 3rd round.
  - Navigator rounds: 1M steps each, every 2nd round.
  - Only about 1 in 10 walker rounds found a better champion.
- **Navigator:** about 10× slower per step than walking.
  - It runs the frozen walker policy underneath.
  - It casts lidar rays.
  - It uses ordinary subprocess environments, not the batched physics.
- **Multipliers for a different machine's estimate:**
  - Another heavy app sharing the CPU slowed past runs noticeably.
  - Changes to the robot model (mass, servo strength; for example `rocky_bob_ego.xml`) don't change speed much. They usually do need retraining from the current champion, though; budget walker rounds for that, not a from-scratch run.

## Caveats

- **Windows is untested.**
  - `batch_env.ProcessBatches` uses Python multiprocessing; on Windows that starts child processes with spawn, which is slower to start.
  - `nice` isn't available there, so background scoring runs at normal priority and competes with training.
  - Benchmark before trusting an estimate.
- **History so far comes from one machine.** The bench ratio assumes that speed scales the same way across tasks, which is roughly true for CPU-bound MuJoCo + PPO but not exact.
