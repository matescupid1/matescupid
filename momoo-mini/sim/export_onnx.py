"""
Export learned skills to small ONNX files the robot's Raspberry Pi Zero can run.

    python export_onnx.py walk            one skill
    python export_onnx.py all             every learned skill

Writes runs/<skill>/policy.onnx  (observation normalisation is baked in, output is
the action in [-1, 1]) and runs/<skill>/policy.json (joint order, standing pose,
action scale, motion keyframes) - everything the robot needs to run the skill.
"""
import json
import os
import sys

import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

from momoo_env import CONTROL_DT, MomooEnv
from skills import BUILTIN_TASKS, all_skills


class Actor(torch.nn.Module):
    def __init__(self, policy, mean, var, clip):
        super().__init__()
        self.policy = policy
        self.register_buffer("mean", torch.tensor(mean, dtype=torch.float32))
        self.register_buffer("std", torch.tensor(np.sqrt(var + 1e-8), dtype=torch.float32))
        self.clip = float(clip)

    def forward(self, obs):
        x = torch.clamp((obs - self.mean) / self.std, -self.clip, self.clip)
        feat = self.policy.mlp_extractor.forward_actor(self.policy.extract_features(x, self.policy.pi_features_extractor))
        return torch.clamp(self.policy.action_net(feat), -1.0, 1.0)


def export(skill):
    folder = os.path.join("runs", skill)
    path = os.path.join(folder, "final")
    if not os.path.exists(path + ".zip"):
        print(f"skip {skill}: not learned yet")
        return False
    env = MomooEnv(task=skill, randomize=False)
    norm = VecNormalize.load(path + "_vecnorm.pkl", DummyVecEnv([lambda: MomooEnv(task=skill, randomize=False)]))
    model = PPO.load(path, device="cpu")
    actor = Actor(model.policy, norm.obs_rms.mean, norm.obs_rms.var, norm.clip_obs).eval()
    dummy = torch.zeros(1, env.observation_space.shape[0])
    onnx_path = os.path.join(folder, "policy.onnx")
    torch.onnx.export(actor, dummy, onnx_path, input_names=["obs"], output_names=["action"],
                      dynamic_axes={"obs": {0: "batch"}, "action": {0: "batch"}}, opset_version=18)
    # newer PyTorch writes the weights to a separate .data file - merge into one file for the robot
    import onnx
    m = onnx.load(onnx_path, load_external_data=True)
    onnx.save_model(m, onnx_path, save_as_external_data=False)
    if os.path.exists(onnx_path + ".data"):
        os.remove(onnx_path + ".data")
    meta = dict(
        skill=skill,
        joints=env.act_names,
        default=env.default.tolist(),
        joint_range=env.jrange.tolist(),
        action_scale=env.action_scale,
        control_dt=CONTROL_DT,
        gait_freq=2.2,
        obs_layout="gravity_body(3), gyro*0.25(3), cmd*[2,2,1](3), q-ref(n), qd*0.05(n), last_action(n), sin/cos phase(2)",
        motion=None,
    )
    if skill not in BUILTIN_TASKS:
        mt = env.motion
        meta["motion"] = dict(t=mt["t"].tolist(), q=mt["q"].tolist(), T=mt["T"], loop=mt["loop"],
                              interp=mt["interp"], cmd=mt["cmd"])
    with open(os.path.join(folder, "policy.json"), "w") as f:
        json.dump(meta, f, indent=1)
    # check: ONNX output == trained policy
    obs = np.random.default_rng(0).normal(size=(1, dummy.shape[1])).astype(np.float32)
    with torch.no_grad():
        a_onnx_ref = actor(torch.tensor(obs)).numpy()
    a_sb3, _ = model.predict(norm.normalize_obs(obs), deterministic=True)
    err = float(np.abs(a_onnx_ref - np.clip(a_sb3, -1, 1)).max())
    print(f"exported {onnx_path}  ({os.path.getsize(onnx_path) // 1024} KB, max difference vs trained policy {err:.1e})")
    return True


if __name__ == "__main__":
    names = sys.argv[1:] or ["all"]
    if names == ["all"]:
        names = list(all_skills())
    for n in names:
        export(n)
