"""Evaluate a trained policy (with pushes) and save a video. Works without a screen."""
import os, sys, platform
if platform.system() == "Linux":
    os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np, imageio
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
from momoo_env import MomooEnv
task = sys.argv[1] if len(sys.argv) > 1 else "stand"
path = sys.argv[2] if len(sys.argv) > 2 else f"runs/{task}/final"
import os.path as osp
if not osp.exists(path + ".zip") and osp.exists(f"runs/{task}/latest.zip"):
    path = f"runs/{task}/latest"
norm = VecNormalize.load(path + "_vecnorm.pkl", DummyVecEnv([lambda: MomooEnv(task=task)])); norm.training = False
model = PPO.load(path, device="cpu")
falls, frames, ep, track = 0, [], 10, []
for k in range(ep):
    env = MomooEnv(task=task, seed=100 + k)          # pushes + randomisation on
    obs, _ = env.reset()
    for i in range(env.max_steps):
        a, _ = model.predict(norm.normalize_obs(obs[None]), deterministic=True)
        obs, r, term, trunc, info = env.step(a[0])
        if k == 0 and i % 2 == 0: frames.append(env.render())
        if 'tracking' in info: track.append(info['tracking'])
        if term: falls += 1; break
print(f"{task}: fell in {falls}/{ep} episodes of {env.max_steps * 0.02:.0f} s with random pushes"
      + (f", motion tracking {np.mean(track):.2f} (1 = perfect)" if track else ""))
imageio.mimsave(f"{task}_eval.mp4", frames, fps=25)
