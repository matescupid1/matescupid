"""
Teach Momoo skills.

    python learn.py --list              show every skill and whether it is learned
    python learn.py wave                learn one skill
    python learn.py wave cheer sway      learn several, one after another
    python learn.py all                 learn everything not learned yet
    python learn.py walk --steps 30000000   longer training for better results
    python learn.py wave --retrain      start that skill over

The brain is kept small (64 + 64 neurons) so the ESP32 in the robot can run it 50 times
a second.  Progress saves every minute or so in runs/<skill>/latest.zip. Stop any time with
Ctrl+C; running the same command again continues where it stopped.
New skills start from the standing-balance brain, so they learn much faster.
"""
import argparse
import multiprocessing as mp
import os
import sys
import time

import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.vec_env import DummyVecEnv, SubprocVecEnv, VecMonitor, VecNormalize

from momoo_env import MomooEnv
from skills import BUILTIN_TASKS, GETUPS, all_skills

DEFAULT_STEPS = {"stand": 1_000_000, "walk": 8_000_000}
MOTION_STEPS = 600_000
GETUP_STEPS = 2_500_000
TRAVEL_STEPS = 4_000_000      # moving skills (run, walk styles) need longer
ORDER_FIRST = ["stand"]
ORDER_LAST = ["walk"]


class Progress(BaseCallback):
    def __init__(self, folder, total, every=150_000):
        super().__init__()
        self.folder, self.total, self.every, self.last, self.t0 = folder, total, every, 0, time.time()

    def _on_step(self):
        if self.num_timesteps - self.last >= self.every:
            self.last = self.num_timesteps
            self.model.save(os.path.join(self.folder, "latest"))
            self.training_env.save(os.path.join(self.folder, "latest_vecnorm.pkl"))
            done = self.num_timesteps - self.start
            rate = done / max(1e-6, time.time() - self.t0)
            left = (self.total - done) / max(rate, 1)
            ep = [e["r"] for e in self.model.ep_info_buffer] or [0]
            ln = [e["l"] for e in self.model.ep_info_buffer] or [0]
            print(f"  {done:>11,} / {self.total:,} steps  |  {rate:5.0f} steps/s  |  ~{left / 60:5.1f} min left  |  "
                  f"reward {sum(ep) / len(ep):7.2f}  episode length {sum(ln) / len(ln):5.0f}", flush=True)
        return True

    def _on_training_start(self):
        self.start = self.num_timesteps
        self.t0 = time.time()


def make_env(skill, seed):
    return lambda: MomooEnv(task=skill, seed=seed)


def learned(skill):
    return os.path.exists(os.path.join("runs", skill, "final.zip"))


def train_skill(skill, steps, envs, retrain, single=False):
    folder = os.path.join("runs", skill)
    os.makedirs(folder, exist_ok=True)
    init = None
    if not retrain and os.path.exists(os.path.join(folder, "latest.zip")):
        init = os.path.join(folder, "latest")
    elif not retrain and os.path.exists(os.path.join(folder, "final.zip")):
        init = os.path.join(folder, "final")
    elif skill not in BUILTIN_TASKS and all_skills()[skill].get("cmd") and learned("walk"):
        init = os.path.join("runs", "walk", "final")           # moving skill: start from walking
    elif skill not in ("stand", "walk") and skill not in GETUPS and learned("stand"):
        init = os.path.join("runs", "stand", "final")          # transfer balance

    venv = VecMonitor((DummyVecEnv if single else SubprocVecEnv)([make_env(skill, i) for i in range(envs)]))
    if init and os.path.exists(init + "_vecnorm.pkl"):
        venv = VecNormalize.load(init + "_vecnorm.pkl", venv)
        venv.training = True
        venv.norm_reward = True
    else:
        venv = VecNormalize(venv, norm_obs=True, norm_reward=True, clip_obs=10.0)

    if init:
        model = PPO.load(init, env=venv, device="cpu")
        model.verbose = 0
        print(f"\n=== {skill}: continuing from {init}")
    else:
        up = skill in GETUPS or skill == "walk"   # the hard skills need many more, smaller learning steps
        model = PPO("MlpPolicy", venv, n_steps=(1024 if skill in GETUPS else 256) if up else 512, batch_size=(2048 if skill in GETUPS else 512) if up else 4096, n_epochs=8 if up else 4, learning_rate=3e-4,
                    gamma=0.995 if skill in GETUPS else 0.99, gae_lambda=0.95, clip_range=0.2, ent_coef=0.004 if skill in GETUPS else 0.0, max_grad_norm=1.0, target_kl=0.03 if up else None,
                    policy_kwargs=dict(net_arch=dict(pi=[64, 64], vf=[128, 128]),
                                       activation_fn=torch.nn.Tanh, log_std_init=-1.2),
                    tensorboard_log="runs", device="cpu", verbose=0)
        print(f"\n=== {skill}: starting fresh")
    model.tensorboard_log = "runs"
    print(f"    {all_skills()[skill]['desc']} - {steps:,} steps on {envs} parallel simulators")
    stopped = False
    try:
        model.learn(total_timesteps=steps, callback=Progress(folder, steps), tb_log_name=skill,
                    reset_num_timesteps=False)
    except KeyboardInterrupt:
        stopped = True
        print("    stopped - progress saved; run the same command to continue")
    model.save(os.path.join(folder, "latest" if stopped else "final"))
    venv.save(os.path.join(folder, ("latest" if stopped else "final") + "_vecnorm.pkl"))
    if not stopped:
        for f in ("latest.zip", "latest_vecnorm.pkl"):
            p = os.path.join(folder, f)
            if os.path.exists(p):
                os.remove(p)
        print(f"    learned! watch it:  python play.py {skill}")
    venv.close()
    return not stopped


def main():
    ap = argparse.ArgumentParser(description="Teach Momoo skills")
    ap.add_argument("skills", nargs="*", help="skill names, or 'all'")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--steps", type=int, default=None, help="training steps per skill")
    ap.add_argument("--envs", type=int, default=max(4, 2 * mp.cpu_count()),
                    help="parallel simulators (default 2 per CPU core)")
    ap.add_argument("--single", action="store_true", help="one process per skill: fastest when you train several skills side by side")
    ap.add_argument("--retrain", action="store_true", help="start the skill over")
    args = ap.parse_args()
    torch.set_num_threads(1)          # leave the CPU cores to the simulators

    sk = all_skills()
    if args.list or not args.skills:
        print("Momoo skills  (learned = trained and saved)")
        for name, s in sk.items():
            mark = "learned" if learned(name) else ("in progress" if os.path.exists(f"runs/{name}/latest.zip") else "-")
            print(f"  {name:14s} {mark:12s} {s['desc']}")
        print("\nTeach one:  python learn.py wave      Teach everything:  python learn.py all")
        return

    todo = args.skills
    if todo == ["all"]:
        motions = [n for n in sk if n not in BUILTIN_TASKS]
        todo = [n for n in ORDER_FIRST + motions + ORDER_LAST if args.retrain or not learned(n)]
        print("Learning:", ", ".join(todo) if todo else "nothing - every skill is already learned")
    for name in todo:
        if name not in sk:
            sys.exit(f"Unknown skill '{name}'. Run  python learn.py --list")
    for name in todo:
        steps = args.steps or DEFAULT_STEPS.get(name, TRAVEL_STEPS if sk[name].get("cmd") else GETUP_STEPS if name in GETUPS else MOTION_STEPS)
        if not train_skill(name, steps, args.envs, args.retrain, args.single):
            break


if __name__ == "__main__":
    main()
