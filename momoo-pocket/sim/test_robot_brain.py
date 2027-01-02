"""Compile the robot's brain code (firmware/MomooPocket/policy.h) on this PC and check that it
gives the same servo angles as the simulator, step by step. Needs g++.   python test_robot_brain.py"""
import ctypes
import os
import subprocess
import tempfile

import numpy as np

import momoo_env as E
from export_robot import pack
from skills import all_skills

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = r'''
#include "policy.h"
static Skill S; static Brain B; static Tilt T;
extern "C" {
int b_load(const void* d, uint32_t n) { bool ok = S.load(d, n); if (ok) { B = Brain(); B.start(&S); } return ok; }
void b_init(const float* q, float phase, float v, float w) { for (int i = 0; i < NJ; i++) B.target[i] = q[i]; B.phase = phase; B.v = v; B.w = w; }
void b_step(const float* g, const float* w, float* out) { B.sense(g, w); const float* q = B.step(); for (int i = 0; i < NJ; i++) out[i] = q[i]; }
int t_cal(const float* a, const float* b) { T = Tilt(); return T.calibrate(a, b); }
void t_up(const float* a, const float* g, float dt, float* up, float* gy) { T.update(a, g, dt); for (int i = 0; i < 3; i++) { up[i] = T.up[i]; gy[i] = T.gyro[i]; } }
}'''


def main():
    d = tempfile.mkdtemp()
    open(d + "/t.cpp", "w").write(SRC)
    subprocess.run(["g++", "-O2", "-Wall", "-shared", "-fPIC", "-I", os.path.join(HERE, "../firmware/MomooPocket"), d + "/t.cpp", "-o", d + "/t.so"], check=True)
    L = ctypes.CDLL(d + "/t.so")
    P = lambda x: np.asarray(x, np.float32).ctypes.data_as(ctypes.c_void_p)
    worst = 0
    for name in all_skills():
        env = E.MomooEnv(name, randomize=False)
        trained = os.path.exists(os.path.join(HERE, "runs", name, "final.zip"))
        rng = np.random.default_rng(0)
        n = env.observation_space.shape[0]
        actor = None if trained else (np.zeros(n), np.ones(n), [x.astype(np.float32) for x in (
            rng.normal(0, .2, (64, n)), rng.normal(0, .1, 64), rng.normal(0, .2, (64, 64)), rng.normal(0, .1, 64), rng.normal(0, .1, (7, 64)), rng.normal(0, .1, 7))])
        blob = pack(name, actor)
        buf = ctypes.create_string_buffer(blob, len(blob))
        assert L.b_load(buf, len(blob)), name
        assert not L.b_load(buf, len(blob) - 4), "a cut-off file must be refused"
        L.b_load(buf, len(blob))
        if trained:
            from stable_baselines3 import PPO
            from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
            p = os.path.join(HERE, "runs", name, "final")
            norm = VecNormalize.load(p + "_vecnorm.pkl", DummyVecEnv([lambda: E.MomooEnv(name, randomize=False)]))
            model = PPO.load(p, device="cpu")
            act = lambda o: model.predict(norm.normalize_obs(o[None]), deterministic=True)[0][0]
        else:
            m, s, W = actor
            act = lambda o: np.clip(W[4] @ np.tanh(W[2] @ np.tanh(W[0] @ np.clip((o - m) / s, -10, 10) + W[1]) + W[3]) + W[5], -1, 1)
        obs, _ = env.reset(seed=1)
        if name == "walk":
            env.cmd = np.array([0.06, 0, 0.2])
            obs = env._obs()
        L.b_init(P(env.target), ctypes.c_float(env.gait_phase), ctypes.c_float(env.cmd[0]), ctypes.c_float(env.cmd[2]))
        err, out = 0, np.zeros(7, np.float32)
        for i in range(190):
            fr = env.hist[-1]
            L.b_step(P(fr[:3]), P(fr[3:6] * 4), P(out) if False else out.ctypes.data_as(ctypes.c_void_p))
            obs, _, term, _, _ = env.step(act(obs))
            err = max(err, float(np.abs(out - env.target).max()))
            if term:
                break
        worst = max(worst, err)
        print(f"{name:14s} {'learned' if trained else 'random brain'}  {i + 1} steps, largest servo difference {np.degrees(err):.4f} deg")
    # tilt sensor glued in at a random angle: after the 2-step calibration it must read the true tilt
    from scipy.spatial.transform import Rotation as Rot
    terr = 0
    for k in range(20):
        M = Rot.random(random_state=k).as_matrix()              # sensor = M @ robot
        up = lambda R: R.T @ [0, 0, 1]
        assert L.t_cal(P(M @ up(np.eye(3)) * 9.8), P(M @ up(Rot.from_euler("y", 30, degrees=True).as_matrix()) * 9.8))
        o, gy = np.zeros(3, np.float32), np.zeros(3, np.float32)
        w = np.array([0.5, -0.3, 0.8])
        R = np.eye(3)
        for i in range(100):
            L.t_up(P(M @ up(R) * 9.8), P(M @ w), ctypes.c_float(0.02), o.ctypes.data_as(ctypes.c_void_p), gy.ctypes.data_as(ctypes.c_void_p))
            last = R
            R = R @ Rot.from_rotvec(w * 0.02).as_matrix()
        terr = max(terr, np.degrees(np.linalg.norm(o - up(last))), np.abs(gy - w).max())
    print(f"tilt sensor in 20 random orientations: largest error {terr:.2f} deg")
    assert worst < np.radians(0.1) and terr < 1.0
    print("robot brain == simulator brain: OK")


if __name__ == "__main__":
    main()
