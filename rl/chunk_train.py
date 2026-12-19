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

# Crab walking and backing up: the champion only shuffles for these. Practise them more often, and pay
# for the share of the commanded speed reached at walking speeds too (track_lin alone keeps ~70 % of its
# reward for standing still when asked for 0.08 m/s).
# strafe_w1 (BOB_SIDE 0.25, BOB_BACK 0.2, BOB_STAIRS 0.4, explore 0.04, steady/smooth_ride off, alive 5)
# learned to crab and back up a little but lost turning by 18M, stairs by 35M and half its forward speed:
# too much noise, too big a change of rewards and mix, and running input stats that drifted under the
# warm-started actor. So: the champion's own rewards except run_progress, a gentler mix with stairs and
# turning kept, little noise, and the input scaling frozen (--freeze-obs).
# strafe_w2 (that, at noise 0.025, lr 1.5e-5, 1M-step critic warmup) still lost turning, stairs and
# forward speed by 10M. The champion's own noise is only 0.0088 and its own round fell apart within a
# few M steps past 178M, so it is a narrow peak: explore at 0.012, a third of the learning rate, and a
# 4M-step warmup so the fresh critic's advantages are worth following before the actor moves.
# strafe_w3 (that) slid the same way, only slower (turn 0.63 -> 0.31 rad/s by 10M). So the actor is now
# also anchored to the champion on the commands it already does well (train.py anchor_to).
DEFAULT_ENV = {
    "BOB_STAIRS": "0.6",
    "BOB_BACK": "0.12",
    "BOB_SIDE": "0.15",
    "BOB_SIDE_MAX": "0.12",
    "BOB_PROGRESS_FROM": "0.03",
}
DEFAULT_REWARD = "run_progress=4,torque_limit=-3,alive=1"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", required=True)
    ap.add_argument("--hours", type=float, default=1.6)
    ap.add_argument("--rate", type=float, default=6000, help="steps/s if this machine has no measured speed yet")
    ap.add_argument("--reward", help=f"reward overrides (default {DEFAULT_REWARD})")
    ap.add_argument("--init", default="policies/rocky_walk.npz")
    ap.add_argument("--explore", type=float, default=0.012, help="first chunk: action noise std")
    ap.add_argument("--lr", type=float, default=5e-6)
    ap.add_argument("--anchor", type=float, default=100.0,
                    help="weight keeping the actor near --init on commands it already does well (train.py --anchor)")
    ap.add_argument("--warmup", type=float, default=4e6, help="first chunk: steps with the actor frozen while the fresh critic learns")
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
               "seed": args.seed, "init": args.init, "explore": args.explore, "lr": args.lr, "warmup": args.warmup, "anchor": args.anchor}
        saved.write_text(json.dumps(cfg, indent=2))
    speed = run / "speed.txt"
    rate = float(speed.read_text()) if speed.exists() else args.rate
    steps = max(1e6, round(args.hours * 3600 * rate / 1e6) * 1e6)

    env = dict(os.environ, PYTHONUNBUFFERED="1", **cfg["env"])
    latest = run / "latest.zip"
    chunk = len(list(run.glob("chunk_*.log")))
    cmd = [sys.executable, str(HERE / "train.py"), "--name", args.name, "--steps", str(steps),
           "--reward", cfg["reward"], "--seed", str(cfg["seed"] + chunk), "--lr", str(cfg["lr"]),
           "--penalty-start", "1", "--target-kl", "0.01", "--freeze-obs",
           "--anchor-npz", str(HERE / cfg["init"]), "--anchor", str(cfg.get("anchor", 0))]
    if latest.exists():
        cmd += ["--resume", str(latest)]
    else:
        cmd += ["--init-npz", str(HERE / cfg["init"]), "--explore", str(cfg["explore"]), "--critic-warmup", str(cfg.get("warmup", 1e6))]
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
