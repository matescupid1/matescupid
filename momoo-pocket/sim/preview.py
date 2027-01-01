"""
Off-screen preview for Momoo Studio: renders the simulation to a JPEG file ~20 times a second.

    python preview.py <skill> live <out.jpg>        newest trained version, reloads as training saves
    python preview.py <skill> reference <out.jpg>   the target motion (animation), no physics
"""
import io
import os
import platform
import sys
import time

if platform.system() == "Linux":
    os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco
import numpy as np
from PIL import Image

from momoo_env import MomooEnv
from watch import load, newest

W, H, FPS = 640, 400, 20


def main():
    skill, mode, out = sys.argv[1], sys.argv[2], sys.argv[3]
    status_file = out + ".txt"
    env = MomooEnv(task=skill, randomize=False)
    m, d = env.m, env.d
    r = mujoco.Renderer(m, H, W)
    cam = mujoco.MjvCamera()
    cam.distance, cam.azimuth, cam.elevation = 0.48, 145, -12
    policy, stamp, version, last_check, status = None, 0.0, 0, 0.0, ""
    env.reset()
    t_ref = 0.0
    while True:
        t0 = time.time()
        if mode == "live":
            if t0 - last_check > 10:
                last_check = t0
                p = newest(skill)
                if p and os.path.getmtime(p + ".zip") > stamp:
                    new = load(p, skill)
                    if new:
                        policy, stamp, version = new, os.path.getmtime(p + ".zip"), version + 1
                        env.reset()
                        status = f"version {version} ({os.path.basename(p)}, saved {time.strftime('%H:%M', time.localtime(stamp))})"
                if policy is None:
                    status = "waiting for the first saved version - start training"
            for _ in range(2):                    # 2 control steps per frame = real time at 25 fps
                a = policy(env._obs()) if policy else np.zeros(env.nu)
                _, _, term, trunc, _ = env.step(a)
                if term or trunc:
                    env.reset()
                    break
        else:
            t_ref += 1.0 / FPS
            d.qpos[env.qadr] = env.reference(t_ref)
            d.qpos[3:7] = [1, 0, 0, 0]
            d.qpos[0] = (env.motion["cmd"][0] if env.motion and env.motion.get("cmd") else 0.0) * t_ref
            d.qpos[2] = env.stand_h
            mujoco.mj_kinematics(m, d)
            d.qpos[2] += 0.001 - min(d.geom_xpos[g][2] - m.geom_size[g][2] for g in env.sole)
            mujoco.mj_forward(m, d)
            status = "target motion (no physics)"
        cam.lookat[:] = [d.qpos[0], d.qpos[1], 0.085]
        r.update_scene(d, cam)
        buf = io.BytesIO()
        Image.fromarray(r.render()).save(buf, "JPEG", quality=80)
        tmp = out + ".tmp"
        with open(tmp, "wb") as f:
            f.write(buf.getvalue())
        for _ in range(3):                        # Windows: the reader may hold the file a moment
            try:
                os.replace(tmp, out)
                break
            except PermissionError:
                time.sleep(0.005)
        try:
            with open(status_file, "w") as f:
                f.write(status)
        except OSError:
            pass
        time.sleep(max(0.0, 1.0 / FPS - (time.time() - t0)))


if __name__ == "__main__":
    main()
