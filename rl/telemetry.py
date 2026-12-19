"""Training-time telemetry: how long our sims take to train, on which machine, so anyone (or any AI) on another
machine can estimate their own training times. Everything lands in rl/telemetry/ (committed to git):

    runs.jsonl     one JSON line per training run: machine, config, wall time, steps, steps/s over the run
    rounds.jsonl   one line per train_rounds.py round: task, wall time including scoring, outcome
    bench.jsonl    one line per `telemetry.py bench`: the same short training job timed on each machine
    TRAINING_TIMES.md   human/AI-readable summary, rebuilt by `telemetry.py report`

    .venv/bin/python telemetry.py bench              # ~1 min: time a short walker-training job on this machine
    .venv/bin/python telemetry.py estimate           # predict this machine's times from bench + history
    .venv/bin/python telemetry.py report             # rebuild TRAINING_TIMES.md
    .venv/bin/python telemetry.py backfill           # (re)build history from runs/*/ TensorBoard logs + rounds log

train.py and nav_train.py record every run automatically (TelemetryCallback). No hostnames or user names are
stored: a machine is described by its hardware only.
"""

import argparse
import datetime
import glob
import json
import os
import pathlib
import platform
import re
import subprocess
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
OUT = HERE / "telemetry"
RUNS_FILE, ROUNDS_FILE, BENCH_FILE = OUT / "runs.jsonl", OUT / "rounds.jsonl", OUT / "bench.jsonl"
REPORT = OUT / "TRAINING_TIMES.md"
SCHEMA = 2   # 2: active_s / paused_s (sleep and stalls left out of steps_per_s), load samples, contended flag
# Runs known to have shared the CPU (from notes made while they ran). A contended run's steps/s says more about the
# other load than about the machine, so `report` keeps it out of the medians.
CONTENDED = {
    "walk_agile": "Webots demo + ROS Docker container + scorer running alongside; dropped from ~4,700 to ~1,700 steps/s",
    "walk_agile2": "same Webots/ROS/scorer load for most of the run; ~5,000 steps/s in the stretch they were off",
}
PAUSE_FACTOR = 20   # an update interval this many times the median one = machine asleep or training paused
BENCH_STEPS = 10 * 24576         # ten PPO updates of the walker's real config (~1 min on an M2 Max)
BENCH_ROBOTS, BENCH_PROCS, BENCH_THREADS = 96, 6, 2


# ---------------------------------------------------------------- machine

def _run(cmd):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=10).stdout.strip()
    except Exception:
        return ""


def machine_info():
    """Hardware and software that decide training speed. No hostname, no user name."""
    info = {"os": f"{platform.system()} {platform.release()}", "arch": platform.machine(),
            "cores": os.cpu_count(), "python": platform.python_version()}
    sysname = platform.system()
    if sysname == "Darwin":
        info["cpu"] = _run(["sysctl", "-n", "machdep.cpu.brand_string"])
        mem = _run(["sysctl", "-n", "hw.memsize"])
        perf, eff = _run(["sysctl", "-n", "hw.perflevel0.physicalcpu"]), _run(["sysctl", "-n", "hw.perflevel1.physicalcpu"])
        if perf:
            info["perf_cores"], info["eff_cores"] = int(perf), int(eff or 0)
    elif sysname == "Linux":
        cpu = re.search(r"model name\s*:\s*(.+)", pathlib.Path("/proc/cpuinfo").read_text()) if pathlib.Path("/proc/cpuinfo").exists() else None
        info["cpu"] = cpu.group(1).strip() if cpu else platform.processor()
        m = re.search(r"MemTotal:\s*(\d+)", pathlib.Path("/proc/meminfo").read_text()) if pathlib.Path("/proc/meminfo").exists() else None
        mem = str(int(m.group(1)) * 1024) if m else ""
    else:   # Windows
        info["cpu"] = os.environ.get("PROCESSOR_IDENTIFIER") or platform.processor()
        mem = ""
        try:
            import ctypes

            class MS(ctypes.Structure):
                _fields_ = [("l", ctypes.c_ulong), ("load", ctypes.c_ulong), ("total", ctypes.c_ulonglong),
                            ("avail", ctypes.c_ulonglong), ("a", ctypes.c_ulonglong), ("b", ctypes.c_ulonglong),
                            ("c", ctypes.c_ulonglong), ("d", ctypes.c_ulonglong), ("e", ctypes.c_ulonglong)]
            s = MS(); s.l = ctypes.sizeof(MS)
            ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(s))
            mem = str(s.total)
        except Exception:
            pass
    info["ram_gb"] = round(int(mem) / 2**30) if mem.isdigit() else None
    for mod in ("torch", "mujoco", "stable_baselines3", "numpy"):
        try:
            info[mod] = __import__(mod).__version__
        except Exception:
            pass
    try:
        import torch
        info["torch_threads"] = torch.get_num_threads()
    except Exception:
        pass
    info["label"] = machine_label(info)
    return info


def machine_label(info):
    ram = f" {info['ram_gb']}GB" if info.get("ram_gb") else ""
    return f"{info.get('cpu') or info.get('arch')} ({info.get('cores')} threads{ram}, {info['os'].split()[0]})"


def _now():
    return datetime.datetime.now().astimezone().isoformat(timespec="seconds")


def _append(path, rec):
    OUT.mkdir(exist_ok=True)
    with open(path, "a") as f:
        f.write(json.dumps(rec) + "\n")


def _load(path):
    if not path.exists():
        return []
    return [json.loads(l) for l in path.read_text().splitlines() if l.strip()]


def task_of(name):
    for key, task in (("round_w", "walk"), ("round_r", "recover"), ("round_n", "nav"), ("recover", "recover"),
                      ("nav", "nav"), ("search", "walk-search"), ("test", "walk-test"), ("walk", "walk")):
        if name.startswith(key) or key in name:
            return task
    return "other"


# ---------------------------------------------------------------- live recording

try:
    from stable_baselines3.common.callbacks import BaseCallback
except ImportError:   # telemetry.py report/estimate work without SB3
    BaseCallback = object


class TelemetryCallback(BaseCallback):
    """Add to model.learn(callback=[...]). Appends one line to telemetry/runs.jsonl when the run ends (also when it
    is interrupted with Ctrl-C), with a steps/s sample about every `every` steps and the time split between
    collecting experience (physics) and learning (PPO updates)."""

    def __init__(self, name, task, config, every=1_000_000):
        super().__init__()
        self.name, self.task, self.config, self.every = name, task, config, every
        self.samples, self.collect_s, self.learn_s = [], 0.0, 0.0
        self._t_roll = self._t_end = None
        self._written = False

    def _on_training_start(self):
        self.t0, self.m0, self.started, self.steps0 = time.time(), time.monotonic(), _now(), int(self.num_timesteps)
        self.loads = []
        self._next = self.steps0 + self.every
        import atexit
        atexit.register(self._write, "interrupted")

    def _on_rollout_start(self):
        t = time.time()
        if self._t_end is not None:
            self.learn_s += t - self._t_end
        self._t_roll = t

    def _on_rollout_end(self):
        t = time.time()
        self.collect_s += t - self._t_roll
        self._t_end = t
        if self.num_timesteps >= self._next:
            self.samples.append([round(t - self.t0, 1), int(self.num_timesteps)])
            if hasattr(os, "getloadavg"):   # 1-min load average vs core count: was anything else busy?
                self.loads.append(round(os.getloadavg()[0], 1))
            self._next += self.every

    def _on_step(self):
        return True

    def _on_training_end(self):
        self._write("finished")

    def _write(self, status):
        if self._written or not hasattr(self, "t0"):
            return
        self._written = True
        wall = time.time() - self.t0
        active = min(wall, time.monotonic() - self.m0)
        steps = int(self.num_timesteps) - self.steps0
        _append(RUNS_FILE, {
            "schema": SCHEMA, "source": "live", "status": status, "run": self.name, "task": self.task,
            "started": self.started, "finished": _now(), "wall_s": round(wall, 1), "active_s": round(active, 1),
            "paused_s": round(wall - active, 1), "load_1min": self.loads,
            "contended": bool(self.loads) and max(self.loads) > 1.5 * (os.cpu_count() or 1),
            "steps_start": self.steps0, "steps_end": int(self.num_timesteps), "steps": steps,
            "steps_per_s": round(steps / active, 1) if active > 0 else None,
            "collect_s": round(self.collect_s, 1), "learn_s": round(self.learn_s, 1),
            "samples": self.samples, "config": self.config, "machine": machine_info(), "machine_assumed": False})


def record_round(task, run, started, wall_s, outcome):
    """train_rounds.py: one line per round (training + scoring + cleanup)."""
    _append(ROUNDS_FILE, {"schema": SCHEMA, "source": "live", "task": task, "run": run, "started": started,
                          "wall_s": round(wall_s, 1), "outcome": outcome, "machine": machine_info(),
                          "machine_assumed": False})


# ---------------------------------------------------------------- backfill from history

def backfill():
    """Rebuild history lines from TensorBoard event files (runs/<name>_<n>/) and runs/rounds/log.md.
    Past runs were all on the machine running this, as far as we know: marked machine_assumed."""
    from tensorboard.backend.event_processing.event_accumulator import EventAccumulator
    me = machine_info()
    live_runs = [r for r in _load(RUNS_FILE) if r["source"] == "live"]
    done = {r["run"] for r in live_runs}
    recs = []
    for d in sorted(glob.glob(str(HERE / "runs" / "*_[0-9]*"))):
        name = re.sub(r"_\d+$", "", pathlib.Path(d).name)
        for f in sorted(glob.glob(d + "/events.out.tfevents.*")):
            try:
                ea = EventAccumulator(f, size_guidance={"scalars": 0})
                ea.Reload()
                fps = ea.Scalars("time/fps") if "time/fps" in ea.Tags()["scalars"] else []
            except Exception:
                continue
            if len(fps) < 3 or name in done:
                continue
            # SB3 logs after each rollout+update: first point is one update in, so add one update's worth back
            step_gap = (fps[1].step - fps[0].step)
            dts = sorted(b.wall_time - a.wall_time for a, b in zip(fps, fps[1:]))
            typical = dts[len(dts) // 2]
            paused = sum(dt - typical for dt in dts if dt > PAUSE_FACTOR * typical)
            wall = fps[-1].wall_time - fps[0].wall_time + typical   # + the first update, before the first point
            active = wall - paused
            steps = fps[-1].step - fps[0].step + step_gap
            per = typical / step_gap
            samples, nxt = [], fps[0].step + 1_000_000
            for e in fps:
                if e.step >= nxt:
                    samples.append([round(e.wall_time - fps[0].wall_time + per * step_gap, 1), int(e.step)])
                    nxt += 1_000_000
            recs.append({"schema": SCHEMA, "source": "tensorboard-backfill", "status": "finished", "run": name,
                         "task": task_of(name),
                         "started": datetime.datetime.fromtimestamp(fps[0].wall_time).astimezone().isoformat(timespec="seconds"),
                         "wall_s": round(wall, 1), "steps_start": int(fps[0].step - step_gap),
                         "steps_end": int(fps[-1].step), "steps": int(steps),
                         "active_s": round(active, 1), "paused_s": round(paused, 1),
                         "steps_per_s": round(steps / active, 1), "samples": samples,
                         "contended": name in CONTENDED, **({"note": CONTENDED[name]} if name in CONTENDED else {}),
                         "config": {"samples_per_update": int(step_gap)}, "machine": me, "machine_assumed": True})
    OUT.mkdir(exist_ok=True)
    with open(RUNS_FILE, "w") as f:
        for r in sorted(recs + live_runs, key=lambda r: r["started"]):
            f.write(json.dumps(r) + "\n")

    rounds, log = [], HERE / "runs" / "rounds" / "log.md"
    live_rounds = [r for r in _load(ROUNDS_FILE) if r["source"] == "live"]
    if log.exists():
        lines = [re.match(r"- (\d{4}-\d\d-\d\d \d\d:\d\d) (.*)", l) for l in log.read_text().splitlines()]
        lines = [(datetime.datetime.strptime(m.group(1), "%Y-%m-%d %H:%M"), m.group(2)) for m in lines if m]
        for i, (t, msg) in enumerate(lines):
            m = re.match(r"round (\d+): (walker|self-righting|navigator) training .*\((\w+)\)", msg)
            if not m or i + 1 >= len(lines):
                continue
            t2, nxt = lines[i + 1]
            if not nxt.startswith(f"round {m.group(1)}:") and "champion" not in nxt:
                continue   # interrupted (a new session started): no clean end time
            task = {"walker": "walk", "self-righting": "recover", "navigator": "nav"}[m.group(2)]
            outcome = "no improvement" if re.search(r"\bno\b.*beat|failed", nxt) else "new champion"
            rounds.append({"schema": SCHEMA, "source": "rounds-log-backfill", "task": task, "run": m.group(3),
                           "started": t.astimezone().isoformat(timespec="seconds"),
                           "wall_s": (t2 - t).total_seconds(), "outcome": outcome, "machine": me,
                           "machine_assumed": True, "note": "minute resolution"})
    with open(ROUNDS_FILE, "w") as f:
        for r in rounds + live_rounds:
            f.write(json.dumps(r) + "\n")
    print(f"backfilled {len(recs)} runs, {len(rounds)} rounds -> {OUT}")


# ---------------------------------------------------------------- benchmark

def bench():
    """Time a short training job with the walker's real config (96 robots, batched physics, PPO 256-256-128) on the
    hardest terrain. A fresh policy falls more than a trained one, so bench steps/s is not real-round steps/s: use the
    ratio between machines (`estimate` does).
    Nothing is saved except one line in bench.jsonl."""
    import numpy as np
    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import VecNormalize
    from batch_env import ProcessBatches

    venv = VecNormalize(ProcessBatches(BENCH_ROBOTS, workers=BENCH_PROCS, threads=BENCH_THREADS),
                        norm_obs=True, norm_reward=True, clip_obs=10.0)
    venv.seed(0)
    for attr in ("fixed_level", "level"):   # hardest terrain, curriculum off: the slow case real rounds train on
        venv.set_attr(attr, 1.0)
    model = PPO("MlpPolicy", venv, device="cpu", seed=0, verbose=0, n_steps=max(64, 24576 // BENCH_ROBOTS),
                batch_size=8192, n_epochs=5, learning_rate=3e-4, target_kl=0.03,
                policy_kwargs=dict(net_arch=dict(pi=[256, 256, 128], vf=[256, 256, 128]),
                                   activation_fn=torch.nn.ELU, log_std_init=-1.0))
    cb = TelemetryCallback("bench", "bench", {}, every=10**12)
    cb._write = lambda status: None
    t0 = time.time()
    model.learn(BENCH_STEPS, callback=cb)
    wall = time.time() - t0
    venv.close()
    rec = {"schema": SCHEMA, "when": _now(), "steps": model.num_timesteps, "wall_s": round(wall, 1),
           "steps_per_s": round(model.num_timesteps / wall, 1), "collect_s": round(cb.collect_s, 1),
           "learn_s": round(cb.learn_s, 1),
           "config": {"robots": BENCH_ROBOTS, "processes": BENCH_PROCS, "threads": BENCH_THREADS,
                      "samples_per_update": 24576, "n_epochs": 5, "batch_size": 8192},
           "machine": machine_info()}
    _append(BENCH_FILE, rec)
    print(f"bench: {rec['steps_per_s']:.0f} steps/s ({rec['steps']} steps in {wall:.0f} s; "
          f"physics {cb.collect_s:.0f} s, learning {cb.learn_s:.0f} s) on {rec['machine']['label']}")
    return rec


# ---------------------------------------------------------------- summaries

def _stats(recs, task):
    every = [r for r in recs if r["task"] == task and r["steps"] >= 500_000]
    rs = [r for r in every if not r.get("contended")]
    if not rs:
        return None
    rates = sorted(r["steps_per_s"] for r in rs)
    return dict(n=len(rs), median=rates[len(rates) // 2], lo=rates[len(rates) // 10], hi=rates[-1 - len(rates) // 10],
                steps=sum(r["steps"] for r in every), hours=sum(r.get("active_s", r["wall_s"]) for r in every) / 3600,
                contended=len(every) - len(rs))


def reference_bench(label):
    bs = [b for b in _load(BENCH_FILE) if b["machine"]["label"] == label]
    return bs[-1] if bs else None


def lineage():
    """Cumulative training behind the current walker champion: every walk run's steps and hours."""
    state = HERE / "runs" / "rounds" / "state.json"
    champ = json.loads(state.read_text())["walker"]["from"] if state.exists() else None
    return champ


def report():
    runs, rounds, benches = _load(RUNS_FILE), _load(ROUNDS_FILE), _load(BENCH_FILE)
    machines = sorted({r["machine"]["label"] for r in runs + benches})
    L = ["# Training times (generated by `rl/telemetry.py report`; do not edit by hand)", "",
         f"Updated {_now()}. Raw data: `runs.jsonl` (per run), `rounds.jsonl` (per train_rounds round), "
         "`bench.jsonl` (same short job timed on each machine). How to use it: `../TELEMETRY.md`.", ""]
    for mach in machines:
        mr = [r for r in runs if r["machine"]["label"] == mach]
        L += [f"## {mach}", ""]
        b = reference_bench(mach)
        if b:
            L += [f"Bench (`telemetry.py bench`): **{b['steps_per_s']:.0f} steps/s** "
                  f"(physics {b['collect_s']:.0f} s / learning {b['learn_s']:.0f} s of {b['wall_s']:.0f} s).", ""]
        L += ["Speeds leave out time the machine was asleep or paused, and runs known to have shared the CPU "
              "(`contended`: e.g. Webots + the ROS container open). Totals include every run.", "",
              "| task | runs (contended) | median steps/s | 10–90 % | total steps | active hours | 10M steps takes |",
              "|---|---|---|---|---|---|---|"]
        for task in ("walk", "walk-search", "walk-test", "recover", "nav"):
            s = _stats(mr, task)
            if s:
                L.append(f"| {task} | {s['n'] + s['contended']} ({s['contended']}) | {s['median']:.0f} | {s['lo']:.0f}–{s['hi']:.0f} | "
                         f"{s['steps'] / 1e6:.0f}M | {s['hours']:.1f} | {1e7 / s['median'] / 60:.0f} min |")
        mrd = [r for r in rounds if r["machine"]["label"] == mach]
        if mrd:
            L += ["", "train_rounds.py rounds (training + scoring + cleanup, wall clock):", "",
                  "| round | count | median minutes | champions found |", "|---|---|---|---|"]
            for task in ("walk", "recover", "nav"):
                t = sorted(r["wall_s"] for r in mrd if r["task"] == task)
                if t:
                    wins = sum(r["outcome"] == "new champion" for r in mrd if r["task"] == task)
                    L.append(f"| {task} | {len(t)} | {t[len(t) // 2] / 60:.0f} | {wins} |")
        L.append("")
    walk = sorted((r for r in runs if r["task"] == "walk"), key=lambda r: r["started"])
    if walk:
        L += ["## Walker champion: how much training it took", "",
              f"Current champion: `{lineage()}`. Its step counter is the cumulative PPO steps along its lineage "
              "(trained from scratch, then resumed through many runs and rounds). All walk runs together:", "",
              f"- {len(walk)} runs, {sum(r['steps'] for r in walk) / 1e6:.0f}M steps, "
              f"{sum(r.get('active_s', r['wall_s']) for r in walk) / 3600:.0f} h of active training, "
              f"{walk[0]['started'][:10]} to {walk[-1]['started'][:10]}", ""]
    REPORT.write_text("\n".join(L))
    print(f"wrote {REPORT}")


def estimate():
    """Scale the reference machine's history by bench speed: this machine's predicted times."""
    me = machine_info()["label"]
    benches = _load(BENCH_FILE)
    mine = [b for b in benches if b["machine"]["label"] == me]
    runs = _load(RUNS_FILE)
    ref_labels = [l for l in {r["machine"]["label"] for r in runs} if reference_bench(l)]
    if not mine:
        sys.exit("No bench for this machine yet: run `telemetry.py bench` first (about a minute).")
    if not ref_labels:
        sys.exit("No machine has both history and a bench yet.")
    ref = max(ref_labels, key=lambda l: sum(r["task"] == "walk" for r in runs if r["machine"]["label"] == l))
    ratio = mine[-1]["steps_per_s"] / reference_bench(ref)["steps_per_s"]
    print(f"this machine: {me}\nreference:    {ref}\nspeed ratio (bench): {ratio:.2f}x\n")
    rr = [r for r in runs if r["machine"]["label"] == ref]
    for task, steps in (("walk", 10e6), ("walk", 100e6), ("recover", 5e6), ("nav", 1e6)):
        s = _stats(rr, task)
        if s:
            print(f"{task:8s} {steps / 1e6:>5.0f}M steps: ~{steps / (s['median'] * ratio) / 3600:.1f} h "
                  f"(reference {s['median']:.0f} steps/s -> here ~{s['median'] * ratio:.0f})")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("cmd", choices=("bench", "estimate", "report", "backfill", "machine"))
    a = p.parse_args()
    if a.cmd == "machine":
        print(json.dumps(machine_info(), indent=1))
    else:
        {"bench": bench, "estimate": estimate, "report": report, "backfill": backfill}[a.cmd]()


if __name__ == "__main__":
    main()
