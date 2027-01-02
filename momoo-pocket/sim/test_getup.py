"""Drop Momoo in random positions and let it get up the way the robot's firmware does: look which side
is up, play that skill, try again if needed (up to 10 times), then stand for 3 seconds.
    python test_getup.py [tries] [first seed]"""
import sys

import mujoco
import numpy as np

import momoo_env as E
from watch import load, newest

NAMES = ("getup_front", "getup_back", "roll_left", "roll_right", "getup_front2", "getup_back2")


def take_over(env, src):
    """Continue the simulation of src in env (same robot, same imperfections)."""
    env.m, env.d = src.m, src.d
    for k in ("delay", "offset", "tilt_bias"):
        setattr(env, k, getattr(src, k))
    env.t, env.steps, env.gait_phase, env.cmd, env.cmd_soft, env.head, env.next_push = 0.0, 0, 0.0, np.zeros(3), np.zeros(3), 0.0, 1e9
    env.target, env.last_action = env.default.copy(), np.zeros(env.nu)
    env.hist = [env._sense()] * E.HISTORY


def run(env, pol, steps):
    for _ in range(steps):
        env.step(pol(env._obs()))


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 20
    first = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    pol = {k: load(newest(k) or sys.exit(f"{k} is not learned yet"), k) for k in NAMES + ("stand",)}
    used, log = [], {}
    for k in range(first, first + n):
        envs = {s: E.MomooEnv(s, seed=5000 + k) for s in pol}
        base = envs["stand"]
        base.reset()
        rng = np.random.default_rng(k)
        q = rng.normal(size=4)
        base.d.qpos[:3], base.d.qpos[3:7] = (0, 0, 0.14), q / np.linalg.norm(q)
        base.d.qvel[:] = rng.normal(size=base.m.nv) * 0.5
        base.d.qpos[base.qadr] = rng.uniform(-0.5, 0.5, base.nu)
        base.d.ctrl[:] = base.d.qpos[base.qadr]
        for _ in range(400):
            mujoco.mj_step(base.m, base.d)
        tries, up = 0, False
        while tries < 10:
            base.d.ctrl[:] = base.default + base.offset          # like the firmware: first straighten all joints
            for _ in range(int(0.8 / base.m.opt.timestep)):
                mujoco.mj_step(base.m, base.d)
            x, y, z = -base._gravity_body()
            if z > 0.9:
                up = True
                break
            s = ("getup_front" if x < 0 else "getup_back") if abs(x) >= abs(y) else ("roll_left" if y < 0 else "roll_right")
            if tries % 2 and s + "2" in pol:
                s += "2"                                         # what failed once often fails again: switch to the other way
            take_over(envs[s], base)
            run(envs[s], pol[s], int((envs[s].motion["T"] + 1.2) / E.CONTROL_DT))
            log.setdefault(s, []).append(-base._gravity_body()[2] > 0.9 if s.startswith("getup") else base._gravity_body()[0] > 0.7)
            tries += 1
        up = -base._gravity_body()[2] > 0.9
        if up:
            take_over(base, base)
            run(base, pol["stand"], 150)
            up = -base._gravity_body()[2] > 0.9
        used.append(tries if up else 99)
    u = np.array(used)
    print(f"dropped {n} times: stood up again {np.sum(u < 99)}, with {', '.join(f'{np.sum(u == i)}x {i} tries' for i in range(0, 11) if np.sum(u == i))}; gave up {np.sum(u == 99)}")
    for s, v in sorted(log.items()):
        print(f"   {s:12s} worked {np.sum(v)} of {len(v)}")


if __name__ == "__main__":
    main()
