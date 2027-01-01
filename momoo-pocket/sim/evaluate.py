"""Test a learned skill with pushes, slippery floors and uneven servos, and save a video.

    python evaluate.py walk          (works without a screen)
"""
import os
import platform
import sys

if platform.system() == "Linux":
    os.environ.setdefault("MUJOCO_GL", "egl")
import imageio
import numpy as np

import momoo_env as E
from watch import load, newest


def run(task, policy, cmd=None, tries=10, video=None):
    falls, track, moved, frames = 0, [], [], []
    for k in range(tries):
        env = E.MomooEnv(task=task, seed=100 + k)
        obs, _ = env.reset()
        fwd = yaw = 0.0
        for i in range(env.max_steps):
            if cmd is not None:
                env.cmd = np.array(cmd, float)
                obs = env._obs()
            obs, _, term, _, info = env.step(policy(obs))
            yaw += info["turn"] * E.CONTROL_DT
            fwd += info["speed"] * E.CONTROL_DT
            if "tracking" in info:
                track.append(info["tracking"])
            if video and k == 0 and i % 2 == 0:
                frames.append(env.render())
            if term:
                falls += 1
                break
        sec = (i + 1) * E.CONTROL_DT
        moved.append((fwd * 100 / sec, np.degrees(yaw) / sec))
    if video:
        imageio.mimsave(video, frames, fps=25)
    return falls, env.max_steps * E.CONTROL_DT, np.mean(track) if track else None, np.mean(moved, axis=0)


def main():
    task = sys.argv[1] if len(sys.argv) > 1 else "stand"
    path = sys.argv[2] if len(sys.argv) > 2 else newest(task)
    if not path:
        sys.exit(f"'{task}' is not learned yet")
    pol = load(path, task)
    if task == "walk":
        tot, txt = 0, []
        for n, c in (("forward", (E.V_MAX, 0, 0)), ("back", (-0.8 * E.V_MAX, 0, 0)), ("turn left", (0, 0, E.W_MAX)),
                     ("turn right", (0, 0, -E.W_MAX)), ("stop", (0, 0, 0))):
            f, T, _, mv = run(task, pol, c, video=f"{task}_eval.mp4" if n == "forward" else None)
            tot += f
            txt.append(f"{n} {mv[0]:.1f} cm/s" if n in ("forward", "back") else f"{n} {mv[1]:.0f} deg/s" if "turn" in n else f"stop drifts {abs(mv[0]):.1f} cm/s")
        print(f"{task}: fell in {tot}/50 tries of {T:.0f} s with random pushes; " + ", ".join(txt))
        return
    f, T, tr, mv = run(task, pol, video=f"{task}_eval.mp4")
    print(f"{task}: fell in {f}/10 episodes of {T:.0f} s with random pushes"
          + (f", motion tracking {tr:.2f} (1 = perfect)" if tr else "") + (f", {mv[0]:.1f} cm/s forward" if abs(mv[0]) > 0.5 else ""))


if __name__ == "__main__":
    main()
