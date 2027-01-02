"""
Pack learned skills into the small files the ESP32 runs.

    python export_robot.py wave        -> runs/wave/policy.bin   (send it with Studio or the Hub)
    python export_robot.py all         ... and builds them all into the firmware (skills_data.h)

policy.bin = network weights + everything needed around them (rhythm, keyframes, limits).
"""
import os
import struct
import sys

import numpy as np

import momoo_env as E
from skills import BUILTIN_TASKS, all_skills

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.normpath(os.path.join(HERE, "..", "firmware", "MomooPocket", "skills_data.h"))
ORDER = ["neck_yaw", "L_shoulder_pitch", "R_shoulder_pitch", "L_hip_pitch", "L_ankle_roll", "R_hip_pitch", "R_ankle_roll"]
MAGIC, VERSION = b"MOMO", 2


def pack(skill, actor=None):
    """actor: (mean, std, [W1,b1,W2,b2,W3,b3]) or None to load runs/<skill>/final."""
    env = E.MomooEnv(task=skill, randomize=False)
    assert env.act_names == ORDER, "joint order changed: update ORDER here and in policy.h"
    if actor is None:
        from stable_baselines3 import PPO
        from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
        path = os.path.join(HERE, "runs", skill, "final")
        if not os.path.exists(path + ".zip"):
            return None
        norm = VecNormalize.load(path + "_vecnorm.pkl", DummyVecEnv([lambda: E.MomooEnv(task=skill, randomize=False)]))
        sd = {k: v.numpy() for k, v in PPO.load(path, device="cpu").policy.state_dict().items()}
        actor = (norm.obs_rms.mean, np.sqrt(norm.obs_rms.var + norm.epsilon),
                 [sd["mlp_extractor.policy_net.0.weight"], sd["mlp_extractor.policy_net.0.bias"],
                  sd["mlp_extractor.policy_net.2.weight"], sd["mlp_extractor.policy_net.2.bias"],
                  sd["action_net.weight"], sd["action_net.bias"]])
    mean, std, W = actor
    nobs, h1, h2 = W[0].shape[1], W[0].shape[0], W[2].shape[0]
    mt = env.motion
    kind = 2 if mt else {"stand": 0, "walk": 1}[skill]
    nk = len(mt["t"]) if mt else 0
    cmd = (mt["cmd"] or [0, 0, 0]) if mt else [0, 0, 0]
    f = lambda *a: np.concatenate([np.asarray(x, np.float32).ravel() for x in a]).astype("<f4").tobytes()
    b = MAGIC + struct.pack("<I", VERSION) + skill.encode()[:23].ljust(24, b"\0")
    b += struct.pack("<8i", kind, env.nu, E.HISTORY, nobs, h1, h2, nk,
                     (1 if mt and mt["loop"] else 0) | (2 if mt and mt["interp"] == "linear" else 0))
    b += f([mt["T"] if mt else 0, cmd[0], cmd[2], E.V_MAX, E.W_MAX, E.LOWPASS],
           [E.GAIT[k] for k in ("freq", "hip", "ankle", "lean", "phase", "hold", "turn", "off", "pivot", "shift")],
           env.action_scale, env.jrange[:, 0], env.jrange[:, 1])
    if mt:
        b += f(mt["t"], mt["q"])
    return b + f(mean, std, *W)


def main():
    names = sys.argv[1:] or ["all"]
    everything = names == ["all"]
    names = list(all_skills()) if everything else names
    blobs = {}
    for n in names:
        b = pack(n)
        if b is None:
            print(f"skip {n}: not learned yet")
            continue
        out = os.path.join(HERE, "runs", n, "policy.bin")
        open(out, "wb").write(b)
        blobs[n] = b
        print(f"exported {n}: {len(b) / 1024:.0f} KB")
    if not blobs:
        sys.exit("nothing exported")
    if everything:
        with open(FW, "w") as h:
            h.write("// Made by sim/export_robot.py - the skills Momoo is born with.\n#pragma once\n#include <stdint.h>\n")
            for n, b in blobs.items():
                w = np.frombuffer(b, "<u4")
                h.write(f"static const uint32_t SK_{n}[] = {{" + ",".join(f"0x{x:x}" for x in w) + "};\n")
            h.write("struct BuiltinSkill { const char* name; const uint32_t* data; uint32_t bytes; };\n"
                    "static const BuiltinSkill BUILTIN_SKILLS[] = {\n"
                    + "".join(f'  {{"{n}", SK_{n}, sizeof(SK_{n})}},\n' for n in blobs) + "};\n"
                    f"static const int N_BUILTIN = {len(blobs)};\n")
        print(f"firmware updated with {len(blobs)} skills: {FW}")


if __name__ == "__main__":
    main()
