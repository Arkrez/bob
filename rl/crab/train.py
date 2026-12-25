"""Train the crab's walking policy with PPO.

    python train.py --name walk --steps 12e6              # add --resume to carry on from runs/walk/latest.zip

Every 0.5M steps it saves latest.zip, vecnormalize.pkl and policy.npz (numpy only, the format rl/policy.py reads).
"""
import argparse
import pathlib
import sys
import time

import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.vec_env import VecNormalize

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from env import CrabEnv   # noqa: E402


def export(model, venv, path):
    pol = model.policy
    a = {}
    for i, l in enumerate([m for m in pol.mlp_extractor.policy_net if isinstance(m, torch.nn.Linear)] + [pol.action_net]):
        a[f"w{i}"], a[f"b{i}"] = l.weight.detach().numpy(), l.bias.detach().numpy()
    np.savez(path, **a, obs_mean=venv.obs_rms.mean.astype(np.float32), obs_var=venv.obs_rms.var.astype(np.float32),
             clip_obs=np.float32(venv.clip_obs), activation=np.array("elu"))


class Log(BaseCallback):
    def __init__(self, run, raw, ramp=3e6):
        super().__init__()
        self.run, self.raw, self.ramp, self.t0, self.n0, self.saved, self.acc, self.n = run, raw, ramp, time.time(), None, 0, {}, 0

    def _on_step(self):
        e = self.raw
        if self.n0 is None:
            self.n0 = self.saved = self.num_timesteps
        e.level = min(1.0, .3 + .7 * self.num_timesteps / self.ramp)
        self.n += 1
        row = dict(speed_err=np.linalg.norm(e.cmd[:, :2] - e.vf[:, :2], axis=1).mean(), turn_err=np.abs(e.cmd[:, 2] - e.vf[:, 2]).mean(),
                   falls_per_min=e.fell.mean() * 3000, motor_W=e.power.mean())
        for k, v in row.items():
            self.acc[k] = self.acc.get(k, 0) + v
        if self.num_timesteps - self.saved >= 500_000:
            self.saved = self.num_timesteps
            self.save()
            r = np.mean([x["r"] for x in self.model.ep_info_buffer]) if self.model.ep_info_buffer else 0
            line = (f"{self.num_timesteps / 1e6:6.2f}M ret {r:6.2f} " + " ".join(f"{k} {v / self.n:.4f}" for k, v in self.acc.items())
                    + f" std {float(self.model.policy.log_std.exp().mean()):.3f} {(self.num_timesteps - self.n0) / (time.time() - self.t0):.0f} steps/s")
            print(line, flush=True)
            with open(self.run / "progress.txt", "a") as f:
                f.write(line + "\n")
            self.acc, self.n = {}, 0
        return True

    def save(self):
        self.model.save(self.run / "latest.zip")
        self.model.get_env().save(str(self.run / "vecnormalize.pkl"))
        export(self.model, self.model.get_env(), self.run / "policy.npz")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--name", default="walk")
    p.add_argument("--steps", type=float, default=12e6, help="total, counting what a resumed run already has")
    p.add_argument("--robots", type=int, default=256)
    p.add_argument("--resume", action="store_true")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--lr", type=float, default=3e-4)
    a = p.parse_args()
    run = HERE / "runs" / a.name
    run.mkdir(parents=True, exist_ok=True)
    raw = CrabEnv(a.robots, seed=a.seed)
    torch.set_num_threads(4)
    if a.resume and (run / "latest.zip").exists():
        venv = VecNormalize.load(str(run / "vecnormalize.pkl"), raw)
        model = PPO.load(run / "latest.zip", env=venv, device="cpu")
    else:
        venv = VecNormalize(raw, clip_obs=10.0, gamma=.99)
        model = PPO("MlpPolicy", venv, n_steps=96, batch_size=6144, n_epochs=4, learning_rate=a.lr, gamma=.99, gae_lambda=.95,
                    clip_range=.2, ent_coef=0.0, max_grad_norm=1.0, target_kl=.025, seed=a.seed, device="cpu",
                    policy_kwargs=dict(net_arch=dict(pi=[128, 128], vf=[256, 128]), activation_fn=torch.nn.ELU, log_std_init=-2.3))
        with torch.no_grad():            # start as the footstep plan alone: no correction
            model.policy.action_net.weight.mul_(.01)
            model.policy.action_net.bias.zero_()
    log = Log(run, raw)
    model.learn(int(a.steps) - model.num_timesteps, callback=log, reset_num_timesteps=not a.resume)
    log.save()
    print("done", run)


if __name__ == "__main__":
    main()
