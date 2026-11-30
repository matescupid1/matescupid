"""
Watch Momoo Mini's skills in the MuJoCo viewer.

    python play.py wave                  one skill
    python play.py wave nod_yes dance    a show: switches skill every few seconds
    python play.py walk                  steer with the keyboard (below)
    python play.py dance --reference     preview a motion before it is learned

Keys (click the viewer window first):
    Up / Down      walk faster forward / backward      Left / Right   turn
    , and .        step sideways                        S              stop walking
    N              next skill in the show               R              reset
"""
import argparse
import os
import time

import mujoco
import mujoco.viewer
import numpy as np

from momoo_env import MomooEnv
from skills import all_skills


def load_policy(skill, model_path=None):
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
    path = model_path or next((p for p in (f"runs/{skill}/final", f"runs/{skill}/latest") if os.path.exists(p + ".zip")), None)
    if path is None:
        raise SystemExit(f"'{skill}' is not learned yet. Run:  python learn.py {skill}   "
                         f"(or preview it:  python play.py {skill} --reference)")
    norm = VecNormalize.load(path + "_vecnorm.pkl", DummyVecEnv([lambda: MomooEnv(task=skill, randomize=False)]))
    norm.training = False
    model = PPO.load(path, device="cpu")
    print(f"loaded {path}")
    return lambda obs: model.predict(norm.normalize_obs(obs[None]), deterministic=True)[0][0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("skills", nargs="*", default=["stand"])
    ap.add_argument("--model", default=None)
    ap.add_argument("--reference", action="store_true", help="play the keyframes without the learned brain")
    ap.add_argument("--seconds", type=float, default=8.0, help="seconds per skill in a show")
    args = ap.parse_args()
    for s in args.skills:
        if s not in all_skills():
            raise SystemExit(f"unknown skill '{s}'. Run  python learn.py --list")

    envs = {s: MomooEnv(task=s, randomize=False) for s in args.skills}
    pols = {s: (None if args.reference else load_policy(s, args.model)) for s in args.skills}
    # all envs share one simulation state so skills chain smoothly
    base = envs[args.skills[0]]
    for e in envs.values():
        e.m, e.d = base.m, base.d
    state = {"cmd": np.zeros(3), "reset": True, "next": False, "i": 0}

    def key(k):
        c = state["cmd"]
        if k == 265: c[0] = min(c[0] + 0.05, 0.25)
        elif k == 264: c[0] = max(c[0] - 0.05, -0.1)
        elif k == 263: c[2] = min(c[2] + 0.2, 0.5)
        elif k == 262: c[2] = max(c[2] - 0.2, -0.5)
        elif k == 44: c[1] = min(c[1] + 0.04, 0.08)
        elif k == 46: c[1] = max(c[1] - 0.04, -0.08)
        elif k == 83: c[:] = 0
        elif k == 82: state["reset"] = True
        elif k == 78: state["next"] = True

    with mujoco.viewer.launch_passive(base.m, base.d, key_callback=key) as v:
        t_switch = time.time() + args.seconds
        env = base
        while v.is_running():
            t0 = time.time()
            skill = args.skills[state["i"]]
            if state["reset"]:
                env = envs[skill]
                obs, _ = env.reset()
                state["reset"] = False
            if state["next"] or (len(args.skills) > 1 and time.time() > t_switch):
                state["i"] = (state["i"] + 1) % len(args.skills)
                state["next"] = False
                t_switch = time.time() + args.seconds
                prev = env
                env = envs[args.skills[state["i"]]]
                env.t, env.steps, env.last_action = 0.0, 0, prev.last_action
                env.cmd, env.air_time, env.gait_freq = np.zeros(3), np.zeros(2), 1.6
                print(f"skill: {args.skills[state['i']]}")
            if env.task == "walk":
                env.cmd = state["cmd"].copy()
            obs = env._obs()
            a = np.zeros(env.nu) if pols[env.task] is None else pols[env.task](obs)
            obs, r, term, trunc, info = env.step(a)
            if term:
                state["reset"] = True
            if trunc:
                env.steps = 0
            v.cam.lookat[:] = [env.d.qpos[0], env.d.qpos[1], 0.12]
            v.sync()
            time.sleep(max(0.0, 0.02 - (time.time() - t0)))


if __name__ == "__main__":
    main()
