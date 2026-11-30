"""
Runs a learned skill (policy.onnx + policy.json from the simulator) on the real robot.
Builds exactly the same observation the simulator gave the policy during training.
"""
import json
import math
import os

import numpy as np
import onnxruntime as ort


class Skill:
    def __init__(self, folder):
        meta = json.load(open(os.path.join(folder, "policy.json")))
        self.name = meta["skill"]
        self.joints = meta["joints"]
        self.default = np.array(meta["default"])
        self.jrange = np.array(meta["joint_range"])
        self.scale = meta["action_scale"]
        self.dt = meta["control_dt"]
        self.gait_freq = meta.get("gait_freq", 2.2)
        self.motion = meta.get("motion")
        if self.motion:
            self.motion["t"] = np.array(self.motion["t"])
            self.motion["q"] = np.array(self.motion["q"])
        so = ort.SessionOptions()
        so.intra_op_num_threads = 1
        self.sess = ort.InferenceSession(os.path.join(folder, "policy.onnx"), so, providers=["CPUExecutionProvider"])
        self.reset()

    def reset(self):
        self.t = 0.0
        self.last_action = np.zeros(len(self.joints))

    def done(self):
        return self.motion is not None and not self.motion["loop"] and self.t >= self.motion["T"]

    def reference(self, t):
        if self.motion is None:
            return self.default
        mt = self.motion
        tt = t % mt["T"] if mt["loop"] else min(t, mt["T"])
        i = int(np.clip(np.searchsorted(mt["t"], tt, side="right") - 1, 0, len(mt["t"]) - 2))
        t0, t1 = mt["t"][i], mt["t"][i + 1]
        a = 0.0 if t1 <= t0 else (tt - t0) / (t1 - t0)
        if mt.get("interp", "smooth") != "linear":
            a = 0.5 - 0.5 * math.cos(math.pi * min(max(a, 0.0), 1.0))
        return mt["q"][i] * (1 - a) + mt["q"][i + 1] * a

    def step(self, gravity_body, gyro_body, q, qd, cmd=(0.0, 0.0, 0.0)):
        """One 50 Hz control step. Returns joint targets (radians, simulator joint order)."""
        if self.motion and self.motion.get("cmd"):
            cmd = self.motion["cmd"]            # moving skill (e.g. run): trained at this speed
        if self.motion:
            ph = 2 * math.pi * (self.t % self.motion["T"]) / self.motion["T"]
        else:
            ph = 2 * math.pi * self.t * self.gait_freq
        obs = np.concatenate([
            gravity_body, np.asarray(gyro_body) * 0.25, np.asarray(cmd) * np.array([2.0, 2.0, 1.0]),
            np.asarray(q) - self.reference(self.t), np.asarray(qd) * 0.05, self.last_action,
            [math.sin(ph), math.cos(ph)],
        ]).astype(np.float32)[None]
        a = self.sess.run(None, {"obs": obs})[0][0]
        target = np.clip(self.reference(self.t + self.dt) + a * self.scale, self.jrange[:, 0], self.jrange[:, 1])
        self.last_action = a
        self.t += self.dt
        return target
