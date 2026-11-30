"""
Teach Momoo a new move by showing it (stop-motion style).

    python record.py high_five

Momoo is held in the air so it can't fall while you pose it.
  1. In the viewer, open the "Control" panel on the right and drag the sliders
     to pose the joints.
  2. Press K to save the pose as the next keyframe (0.8 s after the previous one).
     Press 1-5 first to change the gap to 0.2 / 0.4 / 0.8 / 1.2 / 2.0 s.
  3. U removes the last keyframe, P previews the motion, Z resets to standing.
  4. Press Enter (or close the window) to save skills/<name>.json.
Then teach it:   python learn.py high_five
"""
import argparse
import json
import os
import time

import mujoco
import mujoco.viewer
import numpy as np

from momoo_env import MomooEnv


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("name", help="name for the new skill, e.g. high_five")
    ap.add_argument("--desc", default=None)
    ap.add_argument("--once", action="store_true", help="play once instead of looping")
    args = ap.parse_args()

    env = MomooEnv(task="stand", randomize=False, fast=False)
    m, d = env.m, env.d
    env.reset()
    hold_pos = d.qpos[:7].copy()
    hold_pos[2] += 0.03
    d.ctrl[:] = env.default
    keys = [(0.0, env.default.copy())]
    st = {"gap": 0.8, "save": False, "preview": None, "msg": ""}
    gaps = {49: 0.2, 50: 0.4, 51: 0.8, 52: 1.2, 53: 2.0}

    def key(k):
        if k in gaps:
            st["gap"] = gaps[k]; print(f"gap between keyframes: {st['gap']} s")
        elif k == 75:   # K
            keys.append((keys[-1][0] + st["gap"], d.ctrl.copy()))
            print(f"keyframe {len(keys) - 1} saved at {keys[-1][0]:.1f} s")
        elif k == 85 and len(keys) > 1:   # U
            keys.pop(); print(f"removed - {len(keys) - 1} keyframes left")
        elif k == 80 and len(keys) > 1:   # P
            st["preview"] = time.time(); print("preview")
        elif k == 90:   # Z
            d.ctrl[:] = env.default
        elif k in (257, 335):   # Enter
            st["save"] = True

    print(__doc__)
    with mujoco.viewer.launch_passive(m, d, key_callback=key) as v:
        while v.is_running() and not st["save"]:
            t0 = time.time()
            if st["preview"] is not None:
                tt = time.time() - st["preview"]
                if tt > keys[-1][0] + 0.5:
                    st["preview"] = None
                else:
                    ts = [k[0] for k in keys]
                    i = min(max(int(np.searchsorted(ts, tt, side="right")) - 1, 0), len(keys) - 2)
                    a = np.clip((tt - ts[i]) / max(ts[i + 1] - ts[i], 1e-6), 0, 1)
                    a = 0.5 - 0.5 * np.cos(np.pi * a)
                    d.ctrl[:] = keys[i][1] * (1 - a) + keys[i + 1][1] * a
            for _ in range(10):
                d.qpos[:7] = hold_pos
                d.qvel[:6] = 0
                mujoco.mj_step(m, d)
            v.sync()
            time.sleep(max(0.0, 0.02 - (time.time() - t0)))

    if len(keys) < 2:
        print("No keyframes recorded - nothing saved.")
        return
    keys.append((keys[-1][0] + st["gap"], env.default.copy()))   # return to standing
    out = {"desc": args.desc or f"custom move '{args.name}'", "loop": not args.once, "keys": []}
    for t, q in keys:
        pose = {n: round(float(q[i]), 3) for i, n in enumerate(env.act_names) if abs(q[i] - env.default[i]) > 0.02}
        out["keys"].append({"t": round(float(t), 2), "pose": pose})
    os.makedirs("skills", exist_ok=True)
    path = os.path.join("skills", f"{args.name}.json")
    with open(path, "w") as f:
        json.dump(out, f, indent=2)
    print(f"saved {path} with {len(keys)} keyframes.  Teach it:  python learn.py {args.name}")


if __name__ == "__main__":
    main()
