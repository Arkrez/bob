"""Fine-tune the LiPo walker in chunks that survive being stopped (the LiPo counterpart of ego_train.py).

    python chunk_train.py --name strafe_w1 --hours 1.6 [--env BOB_SIDE=0.3] [train.py args, e.g. --batched
                          --robots 96 --processes 12 --threads 1]

  - first chunk: a new run started from --init (default policies/rocky_walk.npz) with a fresh critic, the
    actor frozen for the first 1M steps while the critic learns what walking is worth, a gentle learning rate;
  - later chunks: resume runs/<name>/latest.zip, so a stopped machine loses at most the last 1M steps.
    Run it again (or in a loop) to carry on.
--hours turns into a step count from this machine's measured speed (runs/<name>/speed.txt, else --rate).
Rewards and env knobs are saved to runs/<name>/chunk_args.txt by the first chunk, so every later chunk
trains on the same ones.
"""

import argparse
import json
import os
import pathlib
import subprocess
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent

# Crab walking and backing up: the champion only shuffles for these. Practise them much more often,
# and pay for the share of the commanded speed reached at walking speeds too (track_lin alone keeps
# ~70 % of its reward for standing still when asked for 0.08 m/s). Fewer stair starts so the extra
# kinds get time, but still 40 % so stairs hold up.
DEFAULT_ENV = {
    "BOB_STAIRS": "0.4",
    "BOB_BACK": "0.2",
    "BOB_SIDE": "0.25",
    "BOB_SIDE_MAX": "0.12",
    "BOB_PROGRESS_FROM": "0.03",
}
# steady / smooth_ride pay for a still body; in the EGO runs they made every run slowly freeze, so off.
# Exploration noise is costly: at std 0.04 the champion's torque_limit cost alone goes from ~-1 to ~-100
# per 20 s episode and the episode total turns negative, which teaches falling early. torque_limit is
# eased to -2 and alive raised to 5 so staying up still pays (champion + 0.04 noise: about +30).
DEFAULT_REWARD = "run_progress=5,steady=0,smooth_ride=0,torque_limit=-2,alive=5"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", required=True)
    ap.add_argument("--hours", type=float, default=1.6)
    ap.add_argument("--rate", type=float, default=6000, help="steps/s if this machine has no measured speed yet")
    ap.add_argument("--reward", help=f"reward overrides (default {DEFAULT_REWARD})")
    ap.add_argument("--init", default="policies/rocky_walk.npz")
    ap.add_argument("--explore", type=float, default=0.04, help="first chunk: action noise std")
    ap.add_argument("--lr", type=float, default=1.5e-5)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--env", action="append", default=[], help="extra KEY=VALUE env settings, e.g. BOB_SIDE=0.3")
    args, rest = ap.parse_known_args()

    run = HERE / "runs" / args.name
    run.mkdir(parents=True, exist_ok=True)
    saved = run / "chunk_args.txt"
    if saved.exists():
        cfg = json.loads(saved.read_text())
    else:
        cfg = {"reward": args.reward or DEFAULT_REWARD, "env": dict(DEFAULT_ENV, **dict(kv.split("=", 1) for kv in args.env)),
               "seed": args.seed, "init": args.init, "explore": args.explore, "lr": args.lr}
        saved.write_text(json.dumps(cfg, indent=2))
    speed = run / "speed.txt"
    rate = float(speed.read_text()) if speed.exists() else args.rate
    steps = max(1e6, round(args.hours * 3600 * rate / 1e6) * 1e6)

    env = dict(os.environ, PYTHONUNBUFFERED="1", **cfg["env"])
    latest = run / "latest.zip"
    chunk = len(list(run.glob("chunk_*.log")))
    cmd = [sys.executable, str(HERE / "train.py"), "--name", args.name, "--steps", str(steps),
           "--reward", cfg["reward"], "--seed", str(cfg["seed"] + chunk), "--lr", str(cfg["lr"]),
           "--penalty-start", "1", "--target-kl", "0.01"]
    if latest.exists():
        cmd += ["--resume", str(latest)]
    else:
        cmd += ["--init-npz", str(HERE / cfg["init"]), "--explore", str(cfg["explore"]), "--critic-warmup", "1e6"]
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
