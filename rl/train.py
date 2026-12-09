"""Train a walking policy for Rocky-Bob with PPO.

    .venv/bin/python train.py                      # 30M steps, all CPU cores
    .venv/bin/python train.py --steps 2e6 --name quick
    .venv/bin/python train.py --resume runs/walk/latest.zip
    .venv/bin/python train.py --batched --robots 96   # batch_env.py: ~1.5x faster at the same robot count

Watch progress:  .venv/bin/tensorboard --logdir runs
Each run writes runs/<name>/: checkpoints, latest.zip, vecnormalize.pkl, policy.npz
(policy.npz is the numpy-only export used by the Webots/ROS runner), and every 1M steps
progress/: a policy snapshot, a short video and a row in progress.md (see progress.py).
"""

import argparse
import os
import pathlib
import shutil
import subprocess
import sys

import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback, CheckpointCallback
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.vec_env import VecNormalize

from env import RockyBobWalk, override_rewards
from recover_env import RockyBobRecover
from batch_env import BatchedWalk, ProcessBatches
from vec import BatchedSubprocVecEnv
from telemetry import TelemetryCallback

HERE = pathlib.Path(__file__).resolve().parent
NICE = ["nice", "-n", "10"] if shutil.which("nice") else []   # background scoring at low priority (not on Windows)


def export_numpy(model, vecnorm, path):
    """Save the actor MLP + observation normalisation as plain numpy arrays."""
    policy = model.policy
    layers = [m for m in policy.mlp_extractor.policy_net if isinstance(m, torch.nn.Linear)]
    arrays = {}
    for i, layer in enumerate(layers + [policy.action_net]):
        arrays[f"w{i}"] = layer.weight.detach().cpu().numpy()
        arrays[f"b{i}"] = layer.bias.detach().cpu().numpy()
    arrays["obs_mean"] = vecnorm.obs_rms.mean.astype(np.float32)
    arrays["obs_var"] = vecnorm.obs_rms.var.astype(np.float32)
    arrays["clip_obs"] = np.array(vecnorm.clip_obs, np.float32)
    arrays["activation"] = np.array("elu")
    np.savez(path, **arrays)


class TerrainLogger(BaseCallback):
    """Log the mean terrain-curriculum level of finished episodes to TensorBoard."""

    def _on_step(self):
        levels = [i["terrain_level"] for i in self.locals["infos"] if "episode" in i and "terrain_level" in i]
        if levels:
            self.logger.record_mean("curriculum/terrain_level", float(np.mean(levels)))
        tall = [i["tall_level"] for i in self.locals["infos"] if "episode" in i and "tall_level" in i]
        if tall:
            self.logger.record_mean("curriculum/tall_level", float(np.mean(tall)))
        return True


class PenaltyRamp(BaseCallback):
    """Ramp the shaping penalties (env.SHAPING) from `start` to full strength over `steps`,
    counted from the start of this run (so a fine-tune can explore new motions before the
    penalties bite)."""

    def __init__(self, start=0.25, steps=10e6):
        super().__init__()
        self.start, self.steps, self.last, self.t0 = start, steps, None, 0

    def _on_training_start(self):
        self.t0 = self.num_timesteps

    def _on_step(self):
        done = (self.num_timesteps - self.t0) / self.steps
        scale = round(self.start + (1 - self.start) * min(1.0, done), 2)
        if scale != self.last:
            self.training_env.env_method("set_penalty_scale", scale)
            self.last = scale
        self.logger.record("curriculum/penalty_scale", scale)
        return True


class CriticWarmup(BaseCallback):
    """Hold the actor still for the first `steps` (counted from the start of this run) so a fresh value
    network can learn what the warm-started actor's walking is worth before its advantages steer it."""

    def __init__(self, steps):
        super().__init__()
        self.steps, self.t0, self.frozen = steps, 0, False

    def actor_params(self):
        pol = self.model.policy
        return [*pol.mlp_extractor.policy_net.parameters(), *pol.action_net.parameters(), pol.log_std]

    def _on_training_start(self):
        self.t0 = self.num_timesteps
        if self.steps > 0:
            for q in self.actor_params():
                q.requires_grad_(False)
            self.frozen = True

    def _on_step(self):
        if self.frozen and self.num_timesteps - self.t0 >= self.steps:
            for q in self.actor_params():
                q.requires_grad_(True)
            self.frozen = False
        self.logger.record("curriculum/critic_warmup", float(self.frozen))
        return True


def init_from_numpy(model, venv, path, explore):
    """Start a new run from a numpy policy export (policies/*.npz): its actor weights and input scaling.
    The value network starts fresh (pair with --critic-warmup)."""
    z = np.load(path)
    pol = model.policy
    layers = [m for m in pol.mlp_extractor.policy_net if isinstance(m, torch.nn.Linear)] + [pol.action_net]
    with torch.no_grad():
        for i, layer in enumerate(layers):
            w, b = torch.as_tensor(z[f"w{i}"]), torch.as_tensor(z[f"b{i}"])
            assert layer.weight.shape == w.shape, f"{path}: layer {i} is {tuple(w.shape)}, the network wants {tuple(layer.weight.shape)}"
            layer.weight.copy_(w)
            layer.bias.copy_(b)
        pol.log_std.fill_(float(np.log(explore)))
    venv.obs_rms.mean = z["obs_mean"].astype(np.float64)
    venv.obs_rms.var = z["obs_var"].astype(np.float64)
    venv.obs_rms.count = 1e7   # the actor only works with this scaling: let new samples nudge it, not replace it


def anchor_to(model, venv, path, weight):
    """Keep the actor close to a reference policy (policies/*.npz) wherever the command is one it already
    does well: standing, forward, running, turning (no sideways and no backward part). Every PPO minibatch
    adds weight * mean squared difference of the action means on those samples, so the new skill (crab
    walking, backing up) can be learned without the rest of the gait drifting off. Fine-tunes of the 178M
    walker lost turning, stairs and speed within ~10M steps without it."""
    z = np.load(path)
    n = sum(1 for k in z.files if k.startswith("w"))
    mods = []
    for i in range(n):
        lin = torch.nn.Linear(*z[f"w{i}"].shape[::-1])
        with torch.no_grad():
            lin.weight.copy_(torch.as_tensor(z[f"w{i}"]))
            lin.bias.copy_(torch.as_tensor(z[f"b{i}"]))
        mods += [lin] + ([torch.nn.ELU()] if i < n - 1 else [])
    teacher = torch.nn.Sequential(*mods).requires_grad_(False)
    # the teacher takes inputs scaled with its own stats; the student sees them scaled with venv's (the same
    # when --freeze-obs and the run started from this npz, but rescale anyway)
    t_mean, t_std = torch.as_tensor(z["obs_mean"]), torch.sqrt(torch.as_tensor(z["obs_var"]) + 1e-8)
    clip = float(z["clip_obs"])
    pol = model.policy
    last = {}
    evaluate = pol.evaluate_actions

    def evaluate_actions(obs, actions):
        last["obs"] = obs
        return evaluate(obs, actions)
    pol.evaluate_actions = evaluate_actions
    step = pol.optimizer.step

    def anchored_step(*a, **kw):
        obs = last.pop("obs", None)
        if obs is not None and weight > 0 and pol.action_net.weight.requires_grad:
            rms = venv.obs_rms
            raw = obs * torch.sqrt(torch.as_tensor(rms.var, dtype=obs.dtype) + venv.epsilon) + torch.as_tensor(rms.mean, dtype=obs.dtype)
            cmd = raw[:, 6:9] / torch.tensor([2.0, 2.0, 1.0])
            keep = (cmd[:, 0] > -0.02) & (cmd[:, 1].abs() < 0.02)
            if keep.any():
                o = obs[keep]
                mean = pol.action_net(pol.mlp_extractor.forward_actor(pol.extract_features(o, pol.pi_features_extractor)))
                with torch.no_grad():
                    ref = teacher(torch.clamp((raw[keep] - t_mean) / t_std, -clip, clip).float())
                loss = weight * torch.mean((mean - ref) ** 2) * keep.float().mean()
                loss.backward()
                model.logger.record_mean("train/anchor_loss", float(loss) / weight)
        return step(*a, **kw)
    pol.optimizer.step = anchored_step


class SaveLatest(BaseCallback):
    def __init__(self, run_dir, every, scorer="progress.py"):
        super().__init__()
        self.run_dir, self.every, self.scorer = run_dir, every, scorer

    def _on_step(self):
        if self.n_calls % self.every == 0:
            self.save()
        return True

    def _on_training_end(self):
        self.save()

    def save(self):
        self.model.save(self.run_dir / "latest.zip")
        venv = self.model.get_env()
        venv.save(str(self.run_dir / "vecnormalize.pkl"))
        export_numpy(self.model, venv, self.run_dir / "policy.npz")
        self.report()

    def report(self):
        """Snapshot the policy and score/record it in the background (see progress.py)."""
        progress = self.run_dir / "progress"
        progress.mkdir(exist_ok=True)
        snap = progress / f"policy_{round(self.model.num_timesteps / 1e6):02d}M.npz"
        if snap.exists():
            return
        shutil.copy(self.run_dir / "policy.npz", snap)
        # the full checkpoint too, so a snapshot keep_best.py picks can be trained on from (train_rounds.py)
        shutil.copy(self.run_dir / "latest.zip", snap.with_suffix(".zip"))
        shutil.copy(self.run_dir / "vecnormalize.pkl", snap.with_name(snap.stem.replace("_", "_vecnormalize_", 1) + ".pkl"))
        with open(progress / "progress.log", "a") as log:
            subprocess.Popen([*NICE, sys.executable, str(HERE / self.scorer), str(snap)],
                             stdout=log, stderr=subprocess.STDOUT, cwd=HERE)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--steps", type=float, default=30e6)
    p.add_argument("--envs", type=int, default=os.cpu_count(), help="worker processes")
    p.add_argument("--per-worker", type=int, default=4,
                   help="robots per worker process (batching cuts the per-step messaging overhead)")
    p.add_argument("--batched", action="store_true",
                   help="walk only: all robots in this process, physics on a thread pool, rewards as array math "
                        "(batch_env.py; same rewards, faster)")
    p.add_argument("--robots", type=int, help="with --batched: how many robots (default --envs x --per-worker)")
    p.add_argument("--threads", type=int, default=2, help="with --batched: physics threads (per process)")
    p.add_argument("--processes", type=int, default=6,
                   help="with --batched: split the robots over this many processes, each a batch of its own")
    p.add_argument("--name", default="walk")
    p.add_argument("--task", choices=("walk", "recover"), default="walk",
                   help="walk (env.py), or recover: self-righting after a fall (recover_env.py)")
    p.add_argument("--resume", help="path to a .zip to keep training")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--explore", type=float, help="with --resume: reset the action noise std to this")
    p.add_argument("--lr", type=float, help="with --resume: learning rate (gentler fine-tunes, e.g. 1e-4)")
    p.add_argument("--target-kl", type=float, help="with --resume: stop each update past this KL (e.g. 0.01)")
    p.add_argument("--obs-stats", help="with --resume: policy.npz whose input scaling matches the checkpoint "
                   "(checkpoints made before vecnormalize was saved with them)")
    p.add_argument("--anchor-npz", help="keep the actor near this policy on commands it already does well (see anchor_to)")
    p.add_argument("--anchor", type=float, default=0.0, help="weight of --anchor-npz (e.g. 20)")
    p.add_argument("--freeze-obs", action="store_true",
                   help="keep the input scaling fixed (rewards still rescale). A warm-started actor only works with "
                        "the scaling it was trained with, and a new command mix drifts the running stats away from it")
    p.add_argument("--freeze-norm", action="store_true",
                   help="with --resume: keep the checkpoint's input and reward scaling fixed. The network only "
                        "works with the scaling it was trained with; a running update drifts it out from under it")
    p.add_argument("--samples", type=int, default=24576,
                   help="samples per PPO update, spread over the robots (more = smoother, fewer updates)")
    p.add_argument("--terrain-cap", type=float,
                   help="walk only: the terrain curriculum stops at this level (0 flat .. 1 roughest)")
    p.add_argument("--reward", default="",
                   help='walk only: override reward weights for this run, e.g. "stair_step=3,stair_progress=6"')
    p.add_argument("--no-ledges", action="store_true",
                   help="walk only: stair practice without the tall steps and ledges (ordinary stairs only)")
    p.add_argument("--init-npz", help="new run, starting from this numpy policy (actor + input scaling; fresh critic)")
    p.add_argument("--critic-warmup", type=float, default=0,
                   help="steps at the start of this run with the actor frozen, so the critic catches up (with --init-npz)")
    p.add_argument("--penalty-start", type=float, default=0.25,
                   help="shaping penalties start at this fraction and ramp to full (1 = no ramp)")
    args = p.parse_args()
    if args.reward:   # here, and in every worker process (they read BOB_REWARD when they import env)
        os.environ["BOB_REWARD"] = args.reward
        override_rewards(args.reward)

    run_dir = HERE / "runs" / args.name
    run_dir.mkdir(parents=True, exist_ok=True)
    # env 0 streams its state so `watch.py --live` can show a robot that is actually training
    def make(rank):
        if args.task == "recover":
            return lambda: Monitor(RockyBobRecover())
        return lambda: Monitor(RockyBobWalk(stream=(rank == 0)))
    if args.batched and args.task == "walk":
        robots = args.robots or args.envs * args.per_worker
        venv = (ProcessBatches(robots, workers=args.processes, threads=args.threads, stream=True) if args.processes > 1
                else BatchedWalk(robots, threads=args.threads, stream=True))
    else:
        robots = args.envs * args.per_worker
        venv = BatchedSubprocVecEnv([make(i) for i in range(robots)], workers=args.envs)
    venv.seed(args.seed)
    n_steps = max(64, args.samples // robots)   # samples per update stay the same whatever the robot count

    if args.resume:
        stats = pathlib.Path(args.resume).with_name("vecnormalize.pkl")
        ckpt = pathlib.Path(args.resume)   # CheckpointCallback saves ppo_<n>_steps.zip + ppo_vecnormalize_<n>_steps.pkl
        own = ckpt.with_name(ckpt.stem.replace("_", "_vecnormalize_", 1) + ".pkl")
        venv = VecNormalize.load(str(own if own.exists() else stats), venv)
        if args.freeze_norm:
            venv.training = False
        if args.obs_stats:   # the network only works with the input scaling it was trained with
            z = np.load(args.obs_stats)
            venv.obs_rms.mean, venv.obs_rms.var = z["obs_mean"].astype(np.float64), z["obs_var"].astype(np.float64)
        model = PPO.load(args.resume, env=venv, device="cpu", custom_objects={"n_steps": n_steps})
        # PPO.load re-applies the seed saved in the checkpoint (to torch, numpy and the envs), so every
        # round resumed from the same champion replayed exactly the same run: use this run's seed
        model.set_random_seed(args.seed)
        if args.lr:   # a good policy needs smaller steps: big updates can knock it off its gait for good
            model.learning_rate = args.lr
            model._setup_lr_schedule()
        if args.target_kl:
            model.target_kl = args.target_kl
        if args.explore:   # a converged policy has almost no noise left to discover new motions with
            model.policy.log_std.data.fill_(float(np.log(args.explore)))
    else:
        venv = VecNormalize(venv, norm_obs=True, norm_reward=True, clip_obs=10.0, gamma=0.99)
        model = PPO(
            "MlpPolicy", venv, device="cpu", seed=args.seed, verbose=1,
            n_steps=n_steps, batch_size=8192, n_epochs=5, learning_rate=3e-4,
            gamma=0.99, gae_lambda=0.95, clip_range=0.2, ent_coef=0.003,
            max_grad_norm=1.0, target_kl=0.03,
            policy_kwargs=dict(net_arch=dict(pi=[256, 256, 128], vf=[256, 256, 128]),
                               activation_fn=torch.nn.ELU, log_std_init=-1.0),
            tensorboard_log=str(HERE / "runs"),
        )
        if args.init_npz:
            init_from_numpy(model, venv, args.init_npz, args.explore or 0.25)
            if args.lr:
                model.learning_rate = args.lr
                model._setup_lr_schedule()
            if args.target_kl:
                model.target_kl = args.target_kl

    if args.anchor_npz and args.anchor > 0:
        anchor_to(model, venv, args.anchor_npz, args.anchor)
    if args.freeze_obs:
        venv.obs_rms.count = 1e15   # new samples then move the running stats by nothing (and it still pickles)
    if args.no_ledges and args.task == "walk":
        venv.env_method("set_tall_practice", False)
    if args.terrain_cap is not None and args.task == "walk":
        venv.env_method("set_terrain_cap", args.terrain_cap)
    every = max(1, int(1e6 // robots))
    model.learn(
        total_timesteps=int(args.steps),
        tb_log_name=args.name,
        reset_num_timesteps=not args.resume,
        callback=[CheckpointCallback(every * 5, str(run_dir / "checkpoints"), name_prefix="ppo", save_vecnormalize=True),
                  SaveLatest(run_dir, every, scorer="recover_eval.py" if args.task == "recover" else "progress.py"),
                  TerrainLogger(), CriticWarmup(args.critic_warmup),
                  PenaltyRamp(start=args.penalty_start, steps=8e6 if args.resume else 10e6),
                  TelemetryCallback(args.name, args.task, {
                      "robots": robots, "batched": bool(args.batched and args.task == "walk"),
                      "processes": args.processes if args.batched else args.envs, "threads": args.threads,
                      "samples_per_update": n_steps * robots, "resume": bool(args.resume), "lr": args.lr,
                      "target_kl": args.target_kl, "steps_requested": int(args.steps), "seed": args.seed})],
    )
    print(f"done: {run_dir}")


if __name__ == "__main__":
    main()
