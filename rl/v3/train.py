"""Train Bob V3's walking + tool policy with PPO.

    python train.py --name crab --steps 20e6
    python train.py --name crab --steps 40e6 --resume       # carries on from runs/crab/latest.zip

Saves every ~0.5M steps: latest.zip, vecnormalize.pkl, policy.npz (numpy-only, same format as rl/policy.py reads).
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
from crab_env import CrabEnv, RATED   # noqa: E402


def export(model, venv, path):
    pol = model.policy
    layers = [m for m in pol.mlp_extractor.policy_net if isinstance(m, torch.nn.Linear)] + [pol.action_net]
    a = {}
    for i, l in enumerate(layers):
        a[f"w{i}"], a[f"b{i}"] = l.weight.detach().numpy(), l.bias.detach().numpy()
    a.update(obs_mean=venv.obs_rms.mean.astype(np.float32), obs_var=venv.obs_rms.var.astype(np.float32),
             clip_obs=np.float32(venv.clip_obs), activation=np.array("elu"))
    np.savez(path, **a)


class Log(BaseCallback):
    def __init__(self, run, raw, ramp):
        super().__init__()
        self.run, self.raw, self.ramp, self.t0, self.n0 = run, raw, ramp, time.time(), None
        self.saved, self.acc, self.n = 0, {}, 0

    def _on_step(self):
        e = self.raw
        if self.n0 is None:
            self.n0 = self.saved = self.num_timesteps
        e.level = min(1.0, .3 + .7 * self.num_timesteps / self.ramp)
        self.n += 1
        ev = np.linalg.norm(e.cmd[:, :2] - e.vf[:, :2], axis=1)
        row = dict(vel_err=ev.mean(), head_err=e.head_err[e.held].mean(), falls=e.fell.mean() * 50 * 60,
                   over=(np.abs(e.tau) > RATED).mean())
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
        export(self.model, self.model.get_env(), self.run / f"policy_{self.num_timesteps / 1e6:05.1f}M.npz")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--name", default="crab")
    p.add_argument("--steps", type=float, default=20e6, help="total, counting what a resumed run already has")
    p.add_argument("--robots", type=int, default=192)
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
        model = PPO("MlpPolicy", venv, n_steps=128, batch_size=6144, n_epochs=4, learning_rate=a.lr, gamma=.99, gae_lambda=.95,
                    clip_range=.2, ent_coef=0.0, max_grad_norm=1.0, target_kl=.025, seed=a.seed, device="cpu",
                    policy_kwargs=dict(net_arch=dict(pi=[256, 128], vf=[256, 128]), activation_fn=torch.nn.ELU, log_std_init=-1.6))
        with torch.no_grad():            # start as the classical controller: zero correction
            model.policy.action_net.weight.mul_(.01)
            model.policy.action_net.bias.zero_()
    log = Log(run, raw, 6e6)
    model.learn(int(a.steps) - model.num_timesteps, callback=log, reset_num_timesteps=not a.resume)
    log.save()
    print("done", run)


if __name__ == "__main__":
    main()
