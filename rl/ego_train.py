"""Train Rocky-Bob to walk carrying the EGO 56 V pack, in chunks that survive being stopped.

    python ego_train.py --name ego_a --hours 1.8 [train.py args, e.g. --batched --robots 96 --processes 12 --threads 1]

Sets the EGO variant for every worker process (env.py: BOB_MODEL, BOB_SERVO_SCALE, ...), then runs train.py:
  - first time: a new run started from the current walker (policies/rocky_walk.npz) with a fresh critic,
    actor frozen for the first 1M steps while the critic learns what walking is worth, and little action
    noise (0.03: at 0.25 the 5.2 kg robot fell within about a second in every episode);
  - with --scratch: a brand-new network (train.py defaults, penalties ramped in);
  - after that: resumes runs/<name>/latest.zip, so a stopped machine or an expired session loses at most
    the last 1M steps. Run it again to carry on.
--hours turns into a step count from this machine's measured speed (runs/<name>/speed.txt, else --rate).
Reward changes for this variant (--reward) are kept in runs/<name>/ego_args.txt on the first run, so
every later chunk trains on the same rewards.
"""

import argparse
import json
import os
import pathlib
import subprocess
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent

EGO_ENV = {
    "BOB_MODEL": "rocky_bob_ego.xml",
    "BOB_SERVO_SCALE": f"{6.0 / 7.4:.4f}",   # the UBEC gives the servos 6.0 V, not the 7.4 V of the rating
    "BOB_BODY_MASS": "0.92,1.12",            # the pack's mass is known; a bit for wiring and the dock
    "BOB_STAIRS": "0.3",                     # mostly walking; low stairs only (no ledges: the pack is in the way)
    "BOB_RUN_MAX": "0.35",                   # carrying 5 kg, "run" means a brisk walk
    "BOB_PROGRESS_FROM": "0.03",             # pay for the share of the commanded speed reached, walking too
}
# Efficiency over speed: mechanical power and torque cost more, servos kept well off stall.
# alive: at 5.2 kg the torque costs alone outweigh the walking rewards (about -3 per second with the
# current walker), so falling at once scored best and every run collapsed to 10-step episodes. A
# bigger alive bonus keeps standing up worth more than giving up. Most of that cost is exploration
# noise: the hip and knee actions span ~1.4-1.7 rad, so std 0.08 asks the servos for ~2 N.m of jitter
# (past stall at 6 V). Warm starts explore at 0.03; torque_limit is eased from -5 to -2 to match.
# steady and smooth_ride pay for a still body: with them on, every EGO run slowly froze and stopped
# turning (steady 0.24 -> 0.75 as speed went 0.24 -> 0.01 m/s), so they are off; turning pays more.
DEFAULT_REWARD = ("power=-0.03,torque=-0.1,torque_limit=-2,alive=10,run_progress=6,gait=3,"
                  "steady=0,smooth_ride=0,track_yaw=5,turn_progress=4")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", required=True)
    ap.add_argument("--hours", type=float, default=1.8)
    ap.add_argument("--rate", type=float, default=2800, help="steps/s if this machine has no measured speed yet")
    ap.add_argument("--reward", help=f"reward overrides for the first chunk (default {DEFAULT_REWARD})")
    ap.add_argument("--init", default="policies/rocky_walk.npz")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--model", help="first chunk: another EGO model, e.g. rocky_bob_ego25.xml (2.5 Ah pack)")
    ap.add_argument("--volts", type=float, help="first chunk: servo supply voltage (default 6.0; the UBEC also does 7.4 and 8.4)")
    ap.add_argument("--env", action="append", default=[], help="first chunk: extra KEY=VALUE env settings, e.g. BOB_BACK=0.15")
    ap.add_argument("--scratch", action="store_true", help="first chunk: a new network instead of the current walker")
    args, rest = ap.parse_known_args()

    run = HERE / "runs" / args.name
    run.mkdir(parents=True, exist_ok=True)
    saved = run / "ego_args.txt"
    if saved.exists():
        cfg = json.loads(saved.read_text())
    else:
        cfg = {"reward": args.reward or DEFAULT_REWARD, "env": dict(EGO_ENV, **({"BOB_MODEL": args.model} if args.model else {}),
                                                                **({"BOB_SERVO_SCALE": f"{args.volts / 7.4:.4f}"} if args.volts else {}),
                                                                **dict(kv.split("=", 1) for kv in args.env)), "seed": args.seed, "scratch": args.scratch}
        saved.write_text(json.dumps(cfg, indent=2))
    speed = run / "speed.txt"
    rate = float(speed.read_text()) if speed.exists() else args.rate
    steps = max(1e6, round(args.hours * 3600 * rate / 1e6) * 1e6)

    env = dict(os.environ, PYTHONUNBUFFERED="1", **cfg["env"])
    latest = run / "latest.zip"
    chunk = len(list(run.glob("chunk_*.log")))
    cmd = [sys.executable, str(HERE / "train.py"), "--name", args.name, "--steps", str(steps),
           "--reward", cfg["reward"], "--seed", str(cfg["seed"] + chunk)]
    if cfg.get("scratch"):
        cmd += ["--resume", str(latest)] if latest.exists() else ["--penalty-start", "0.1"]
    elif latest.exists():
        cmd += ["--resume", str(latest), "--lr", "1.5e-5", "--penalty-start", "1", "--target-kl", "0.01"]
    else:
        cmd += ["--init-npz", str(HERE / args.init), "--explore", "0.03", "--critic-warmup", "1e6", "--lr", "1.5e-5",
                "--penalty-start", "1", "--target-kl", "0.01"]
    cmd += rest
    log = run / f"chunk_{chunk:02d}.log"
    print(f"chunk {chunk}: {steps / 1e6:.0f}M steps (~{args.hours} h at {rate:.0f}/s) -> {log}", flush=True)
    t0 = time.time()
    with open(log, "w") as f:
        f.write(" ".join(cmd) + "\n" + json.dumps(cfg) + "\n")
        f.flush()
        code = subprocess.call(cmd, env=env, cwd=HERE, stdout=f, stderr=subprocess.STDOUT)
    took = time.time() - t0
    if code == 0 and took > 600:
        speed.write_text(f"{steps / took:.0f}")
    print(f"chunk {chunk}: exit {code} after {took / 60:.0f} min", flush=True)
    sys.exit(code)


if __name__ == "__main__":
    main()
