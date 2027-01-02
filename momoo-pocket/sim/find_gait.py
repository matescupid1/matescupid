"""Find a good starting walking rhythm for walking (random search + evolution, ~1 minute).
Run it again after changing the body in cad/pocket_gen.py. Writes gait.json."""
import json
import multiprocessing as mp
import sys
import time

import numpy as np

import momoo_env as E

KEYS = ("freq", "hip", "ankle", "lean", "phase", "hold", "turn", "off", "pivot", "shift")
LO = np.array([1.8, 0.18, 0.04, -0.04, -2.2, 0.5, -0.4, -0.08, 0.06, -0.6])
HI = np.array([2.7, 0.34, 0.12, 0.03, -1.1, 1.6, -0.1, 0.02, 0.20, 0.6])
# phase around -90 degrees: lean over one foot while the other leg swings through
env = None


def score(x, full=False):
    global env
    env = env or E.MomooEnv("walk", randomize=True)
    out = []
    base = dict(zip(KEYS, x))
    E.GAIT.update(base)
    for cmd in ((1, 0), (0, 1)):                     # forward, then turning
        for k in range(4):
            env.reset(seed=k)
            env.next_push = 99
            env.cmd = np.array([cmd[0] * E.V_MAX, 0, cmd[1] * E.W_MAX])
            p0, yaw = env.d.qpos[:2].copy(), 0.0
            n, fell, wob = 190, False, 0.0
            for i in range(n):
                _, _, fell, _, info = env.step(np.zeros(env.nu))
                yaw += info["turn"] * E.CONTROL_DT
                wob += float(np.sum((info["wobble"] - [0, 0, info["turn"] * 0 + env.cmd_soft[2]]) ** 2)) / n
                if fell:
                    break
            d = env.d.qpos[:2] - p0
            out.append((d[0] / 3.8 if cmd[0] else yaw / 3.8, abs(d[1]) / 3.8, fell, wob))
    o = np.array(out, float)
    s = 1.5 * min(o[:4, 0].mean() / E.V_MAX, 1.0) - 0.5 * o[:4, 1].mean() / E.V_MAX - np.abs(o[4:, 0] / E.W_MAX - 1).mean() - 2.0 * o[:, 2].mean() - 0.08 * o[:, 3].mean()
    return (s, o) if full else s


if __name__ == "__main__":
    t0, budget = time.time(), float(sys.argv[1]) if len(sys.argv) > 1 else 50
    rng = np.random.default_rng(0)
    with mp.Pool() as pool:
        X = rng.uniform(LO, HI, (240, 10))
        S = np.array(pool.map(score, X))
        mean, std = X[np.argsort(-S)[:12]], None
        best, bs = X[S.argmax()], S.max()
        sig = (HI - LO) * 0.12
        while time.time() - t0 < budget:
            par = mean[rng.integers(len(mean), size=40)]
            X = np.clip(par + rng.normal(0, 1, par.shape) * sig, LO, HI)
            S2 = np.array(pool.map(score, X))
            allX, allS = np.vstack([mean, X]), np.concatenate([np.sort(S)[::-1][:len(mean)], S2])
            o = np.argsort(-allS)[:12]
            mean, S, sig = allX[o], allS[o], sig * 0.9
            best, bs = mean[0], S[0]
    s, o = score(best, True)
    print(f"best rhythm {dict(zip(KEYS, best.round(3)))}  score {s:.2f}")
    print(f"forward {o[:4, 0].mean() * 100:.1f} cm/s, turning {np.degrees(o[4:, 0].mean()):.0f} deg/s, falls {int(o[:, 2].sum())}/8  wobble {o[:4, 3].mean():.1f}  (rhythm only, nothing learned yet)")
    json.dump(dict(zip(KEYS, [round(float(v), 4) for v in best])), open("gait.json", "w"))
