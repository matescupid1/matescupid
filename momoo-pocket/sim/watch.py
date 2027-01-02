"""
Watch Momoo Pocket learn, live, while training runs in another window.

    python watch.py walk          (or stand, wave, ...)

Opens the 3D viewer and plays the newest saved version of the skill. Every time the
training saves progress (every couple of minutes) the viewer switches to the improved
version, so you see it get better in front of you. Walking follows the arrow keys:

    Up / Down   faster forward / backward      Left / Right   turn
    S           stop                           R              restart from standing
Drag with the mouse to look around, scroll to zoom, double-click Momoo then
Ctrl + right-drag to give it a push.
"""
import argparse
import os
import time

import mujoco
import mujoco.viewer
import numpy as np

from momoo_env import V_MAX, W_MAX, MomooEnv, steer


def newest(skill):
    """Path (without .zip) of the most recent checkpoint, or None."""
    cands = [f"runs/{skill}/latest", f"runs/{skill}/final"]
    cands = [c for c in cands if os.path.exists(c + ".zip") and os.path.exists(c + "_vecnorm.pkl")]
    return max(cands, key=lambda c: os.path.getmtime(c + ".zip")) if cands else None


def load(path, skill):
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
    for _ in range(5):                       # the trainer may be writing the file right now
        try:
            norm = VecNormalize.load(path + "_vecnorm.pkl", DummyVecEnv([lambda: MomooEnv(task=skill, randomize=False)]))
            norm.training = False
            model = PPO.load(path, device="cpu")
            return lambda o: model.predict(norm.normalize_obs(o[None]), deterministic=True)[0][0]
        except Exception:
            time.sleep(1)
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("skill", nargs="?", default="walk")
    ap.add_argument("--check", type=float, default=10.0, help="seconds between checks for a newer version")
    args = ap.parse_args()

    env = MomooEnv(task=args.skill, randomize=False)
    policy, stamp, version = None, 0.0, 0
    state = {"cmd": np.array([0.06, 0.0, 0.0]), "reset": True}

    def key(k):
        c = state["cmd"]
        if k == 265: c[0] = min(c[0] + 0.02, 0.06)
        elif k == 264: c[0] = max(c[0] - 0.02, -0.048)
        elif k == 263: c[2] = min(c[2] + 0.15, 0.3)
        elif k == 262: c[2] = max(c[2] - 0.15, -0.3)
        elif k == 83: c[:] = 0
        elif k == 82: state["reset"] = True

    print(f"Waiting for the first saved '{args.skill}' brain... (start training in another window:"
          f"  python learn.py {args.skill})")
    with mujoco.viewer.launch_passive(env.m, env.d, key_callback=key) as v:
        last_check = 0.0
        while v.is_running():
            t0 = time.time()
            if t0 - last_check > args.check:
                last_check = t0
                p = newest(args.skill)
                if p and os.path.getmtime(p + ".zip") > stamp:
                    new = load(p, args.skill)
                    if new:
                        policy, stamp, version = new, os.path.getmtime(p + ".zip"), version + 1
                        state["reset"] = True
                        print(f"[{time.strftime('%H:%M:%S')}] now showing version {version} of '{args.skill}' ({p})")
            if state["reset"]:
                env.reset()
                state["reset"] = False
            if env.task == "walk":
                env.cmd = steer(state["cmd"][0] / V_MAX, state["cmd"][2] / W_MAX)
            obs = env._obs()
            a = policy(obs) if policy else np.zeros(env.nu)
            _, _, term, trunc, _ = env.step(a)
            if term or trunc:
                state["reset"] = True        # fell or finished: stand it back up and try again
            v.cam.lookat[:] = [env.d.qpos[0], env.d.qpos[1], 0.085]
            v.sync()
            time.sleep(max(0.0, 0.02 - (time.time() - t0)))


if __name__ == "__main__":
    main()
