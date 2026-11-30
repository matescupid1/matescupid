"""
Momoo Mini reinforcement-learning environment (Gymnasium + MuJoCo).

Skills (see skills.py)
  stand  - keep balance in place, survive random pushes
  walk   - follow a commanded velocity (forward/back, sideways, turn)
  getup  - start lying on the front or back and get up to standing
  <motion> - any keyframe motion from the skill library (wave, bow, dance, ...)
             or recorded with record.py. Momoo learns to follow the motion while
             keeping its balance.

The policy outputs a correction around a reference pose (the standing pose, or the
motion's keyframes at the current time), which makes learning much faster.

Only signals the real robot can measure are given to the policy: IMU (gravity
direction + gyro), servo positions and speeds, last action, command and a clock.

Fast mode (default): physics at 250 Hz and, for every skill except getup, only the
feet collide with the floor. Roughly 2-3x faster than the full-contact model.
"""
import numpy as np
import gymnasium as gym
from gymnasium import spaces
import mujoco

from skills import BUILTIN_TASKS, get_motion

CONTROL_DT = 0.02             # policy runs at 50 Hz, like the real servo bus


class MomooEnv(gym.Env):
    metadata = {"render_modes": ["rgb_array"], "render_fps": 50}

    def __init__(self, task="walk", model_path="momoo_mini.xml", randomize=True, seed=None, fast=True):
        self.task = task
        self.randomize = randomize
        self.m = mujoco.MjModel.from_xml_path(model_path)
        if fast:
            self.m.opt.timestep = 0.004
            if task != "getup":
                floor = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
                soles = {mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_GEOM, f"{s}_sole") for s in "RL"}
                for g in range(self.m.ngeom):
                    if g != floor and g not in soles:
                        self.m.geom_contype[g] = 0
                        self.m.geom_conaffinity[g] = 0
        self.d = mujoco.MjData(self.m)
        self.frame_skip = int(round(CONTROL_DT / self.m.opt.timestep))
        self.rng = np.random.default_rng(seed)

        self.nu = self.m.nu
        self.act_names = [mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_ACTUATOR, i) for i in range(self.nu)]
        self.idx = {n: i for i, n in enumerate(self.act_names)}
        jids = self.m.actuator_trnid[:, 0]
        self.qadr = self.m.jnt_qposadr[jids]
        self.vadr = self.m.jnt_dofadr[jids]
        self.jrange = self.m.jnt_range[jids].copy()

        # the CAD pose (all joints at 0) is already a slight crouch
        self.default = np.zeros(self.nu)
        self.stand_h = float(self.m.body_pos[1][2])
        self.torque_max = float(self.m.actuator_forcerange[0][1])

        # motion skill: build the reference trajectory
        self.motion = None
        if task not in BUILTIN_TASKS:
            spec = get_motion(task)
            times = np.array([k[0] for k in spec["keys"]], dtype=float)
            poses = []
            for _, pose in spec["keys"]:
                q = self.default.copy()
                for j, v in pose.items():
                    if j in self.idx:           # joints this build doesn't have are skipped
                        q[self.idx[j]] = v
                poses.append(np.clip(q, self.jrange[:, 0], self.jrange[:, 1]))
            self.motion = dict(t=times, q=np.array(poses), T=float(times[-1]), loop=spec.get("loop", True),
                               interp=spec.get("interp", "smooth"), cmd=spec.get("cmd"))
        # a moving skill (run, imported walk styles...) has a speed target to travel at
        self.travel = bool(self.motion and self.motion["cmd"])

        self.action_scale = 0.9 if task == "getup" else 0.35
        self.sole = [mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_GEOM, f"{s}_sole") for s in "RL"]
        self.imu = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, "imu")
        self._mass0 = self.m.body_mass.copy()
        self._gain0 = self.m.actuator_gainprm[:, 0].copy()
        self._bias0 = self.m.actuator_biasprm[:, 1].copy()
        self._fric0 = self.m.geom_friction[:, 0].copy()

        obs_dim = 3 + 3 + 3 + self.nu * 3 + 2
        self.observation_space = spaces.Box(-np.inf, np.inf, (obs_dim,), np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, (self.nu,), np.float32)
        if self.motion and self.travel:
            self.max_steps = 1000
        elif self.motion:
            reps = 2 if self.motion["loop"] else 1
            self.max_steps = int((self.motion["T"] * reps + 1.0) / CONTROL_DT)
        else:
            self.max_steps = {"stand": 750, "walk": 1000, "getup": 300}[task]
        self.renderer = None

    # ------------------------------------------------------------------ helpers
    def reference(self, t):
        if self.motion is None:
            return self.default
        mt = self.motion
        tt = t % mt["T"] if mt["loop"] else min(t, mt["T"])
        i = int(np.searchsorted(mt["t"], tt, side="right")) - 1
        i = int(np.clip(i, 0, len(mt["t"]) - 2))
        t0, t1 = mt["t"][i], mt["t"][i + 1]
        a = 0.0 if t1 <= t0 else (tt - t0) / (t1 - t0)
        if mt["interp"] != "linear":                             # few keys: ease in/out
            a = 0.5 - 0.5 * np.cos(np.pi * np.clip(a, 0, 1))
        return mt["q"][i] * (1 - a) + mt["q"][i + 1] * a

    def _phase(self):
        if self.motion:
            return 2 * np.pi * (self.t % self.motion["T"]) / self.motion["T"]
        return 2 * np.pi * self.t * self.gait_freq

    def _gravity_body(self):
        R = self.d.site_xmat[self.imu].reshape(3, 3)
        return R.T @ np.array([0.0, 0.0, -1.0])

    def _gyro(self):
        R = self.d.site_xmat[self.imu].reshape(3, 3)
        return R.T @ self.d.qvel[3:6]

    def _yaw_frame_vel(self):
        q = self.d.qpos[3:7]
        yaw = np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
        c, s = np.cos(yaw), np.sin(yaw)
        v = self.d.qvel[0:3]
        return np.array([c * v[0] + s * v[1], -s * v[0] + c * v[1], v[2]])

    def _foot_contacts(self):
        return np.array([self.d.geom_xpos[g][2] < 0.0025 for g in self.sole], dtype=float)

    def _obs(self):
        noise = 1.0 if self.randomize else 0.0
        q = self.d.qpos[self.qadr] - self.reference(self.t)
        qd = self.d.qvel[self.vadr]
        g = self._gravity_body() + self.rng.normal(0, 0.02 * noise, 3)
        w = self._gyro() + self.rng.normal(0, 0.1 * noise, 3)
        ph = self._phase()
        o = np.concatenate([
            g, w * 0.25, self.cmd * np.array([2.0, 2.0, 1.0]),
            q + self.rng.normal(0, 0.01 * noise, self.nu),
            qd * 0.05 + self.rng.normal(0, 0.05 * noise, self.nu),
            self.last_action, [np.sin(ph), np.cos(ph)],
        ])
        return o.astype(np.float32)

    def _randomize(self):
        if not self.randomize:
            return
        self.m.body_mass[:] = self._mass0 * self.rng.uniform(0.9, 1.1, self.m.nbody)
        k = self.rng.uniform(0.85, 1.15, self.nu)
        self.m.actuator_gainprm[:, 0] = self._gain0 * k
        self.m.actuator_biasprm[:, 1] = self._bias0 * k
        self.m.geom_friction[:, 0] = self._fric0 * self.rng.uniform(0.6, 1.2)

    def _sample_cmd(self):
        if self.travel:
            return np.array(self.motion["cmd"], dtype=float)
        if self.task != "walk" or self.rng.random() < 0.1:
            return np.zeros(3)
        return np.array([self.rng.uniform(-0.05, 0.12), self.rng.uniform(-0.04, 0.04), self.rng.uniform(-0.4, 0.4)])

    # ------------------------------------------------------------------ gym API
    def reset(self, seed=None, options=None):
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        mujoco.mj_resetData(self.m, self.d)
        self._randomize()
        if self.task == "getup":
            ang = (np.pi / 2 if self.rng.random() < 0.5 else -np.pi / 2) + self.rng.normal(0, 0.1)
            self.d.qpos[3:7] = [np.cos(ang / 2), 0, np.sin(ang / 2), 0]
            self.d.qpos[2] = 0.04
            self.d.qpos[self.qadr] = self.rng.uniform(-0.3, 0.3, self.nu) * 0.5
        else:
            self.d.qpos[self.qadr] = self.default + self.rng.normal(0, 0.03, self.nu)
            self.d.qpos[2] = self.stand_h + 0.003
        self.d.ctrl[:] = self.d.qpos[self.qadr]
        mujoco.mj_forward(self.m, self.d)
        for _ in range(100 if self.task == "getup" else 10):
            mujoco.mj_step(self.m, self.d)
        # start motion skills at a random point so every part gets practised
        self.t = float(self.rng.uniform(0, self.motion["T"])) if (self.motion and self.randomize) else 0.0
        if self.motion and self.travel and self.randomize and self.rng.random() < 0.7:
            mujoco.mj_resetData(self.m, self.d)                  # start mid-stride, already moving
            self.d.qpos[self.qadr] = self.reference(self.t)
            mujoco.mj_kinematics(self.m, self.d)
            self.d.qpos[2] += 0.001 - min(self.d.geom_xpos[g][2] - self.m.geom_size[g][2] for g in self.sole)
            self.d.qvel[0] = self.motion["cmd"][0] * self.rng.uniform(0.3, 1.0)
            self.d.ctrl[:] = self.d.qpos[self.qadr]
            mujoco.mj_forward(self.m, self.d)
        self.t0 = self.t
        self.steps = 0
        self.cmd = self._sample_cmd()
        self.gait_freq = 2.2
        self.last_action = np.zeros(self.nu)
        self.air_time = np.zeros(2)
        self.next_push = self.t + self.rng.uniform(2.0, 5.0)
        return self._obs(), {}

    def step(self, action):
        a = np.clip(action, -1, 1)
        ref = self.reference(self.t + CONTROL_DT)
        target = np.clip(ref + a * self.action_scale, self.jrange[:, 0], self.jrange[:, 1])
        self.d.ctrl[:] = target
        torque_sq = 0.0
        for _ in range(self.frame_skip):
            mujoco.mj_step(self.m, self.d)
            torque_sq += float(np.dot(self.d.actuator_force, self.d.actuator_force)) / self.torque_max ** 2
        torque_sq /= self.frame_skip
        self.t += CONTROL_DT
        self.steps += 1

        if self.task != "getup" and self.randomize and self.t > self.next_push:
            push = 0.12 if self.motion is None else 0.06
            self.d.qvel[0:2] += self.rng.uniform(-push, push, 2)
            self.next_push = self.t + self.rng.uniform(2.0, 5.0)
        if self.task == "walk" and self.steps % 250 == 0:
            self.cmd = self._sample_cmd()

        g = self._gravity_body()
        upright = -g[2]
        z = self.d.qpos[2]
        v = self._yaw_frame_vel()
        w = self._gyro()
        q = self.d.qpos[self.qadr]
        qd = self.d.qvel[self.vadr]
        contact = self._foot_contacts()
        rate = float(np.sum((a - self.last_action) ** 2))
        info = {}

        if self.task == "getup":
            height = np.clip(z / self.stand_h, 0, 1.1)
            standing = float(z > 0.9 * self.stand_h and upright > 0.9)
            r = (1.5 * height + 1.0 * upright + 3.0 * standing
                 - 0.02 * rate - 0.01 * torque_sq - 1e-4 * float(np.sum(qd ** 2)))
            if standing:
                r -= 0.2 * float(np.sum((q - self.default) ** 2))
            terminated = False
            info["standing"] = standing
        elif self.motion is not None:
            err = q - self.reference(self.t)
            track = float(np.exp(-np.sum(err ** 2) / 0.3))
            if self.travel:     # move like the clip AND travel at its speed
                # gentler slopes so half-way attempts already pay (otherwise it learns to stand still)
                leg = [i for i, n in enumerate(self.act_names) if "hip" in n or "knee" in n or "ankle" in n]
                track = float(0.7 * np.exp(-np.sum(err[leg] ** 2) / 0.8) + 0.3 * np.exp(-np.sum(err ** 2) / 1.5))
                lin_err = (v[0] - self.cmd[0]) ** 2 + (v[1] - self.cmd[1]) ** 2
                move = (2.0 * np.exp(-lin_err / 0.03) + 1.0 * np.clip(v[0] / self.cmd[0], -0.5, 1.0)
                        + 0.5 * np.exp(-(w[2] - self.cmd[2]) ** 2 / 0.1) - 0.5 * v[2] ** 2)
                info["speed"] = float(v[0])
            else:               # move in place
                move = 0.3 * float(np.sum(contact) == 2) - 0.5 * float(v[0] ** 2 + v[1] ** 2)
            r = (3.0 * track + 0.5 * upright + 0.3 + move
                 - 0.05 * float(w[0] ** 2 + w[1] ** 2)
                 - 0.01 * rate - 0.02 * torque_sq - 2e-5 * float(np.sum(qd ** 2)))
            terminated = bool(upright < 0.5 or z < 0.55 * self.stand_h)
            if terminated:
                r -= 5.0
            info["tracking"] = track
        else:
            lin_err = (v[0] - self.cmd[0]) ** 2 + (v[1] - self.cmd[1]) ** 2
            yaw_err = (w[2] - self.cmd[2]) ** 2
            moving = float(np.linalg.norm(self.cmd) > 0.02)
            first = contact * (self.air_time > 0)
            air_rew = float(np.sum((self.air_time - 0.15) * first)) * moving
            self.air_time = (self.air_time + CONTROL_DT) * (1 - contact)
            foot_vel = 0.0
            for i, gid in enumerate(self.sole):
                if contact[i]:
                    vel = np.zeros(6)
                    mujoco.mj_objectVelocity(self.m, self.d, mujoco.mjtObj.mjOBJ_GEOM, gid, vel, 0)
                    foot_vel += float(np.sum(vel[3:5] ** 2))
            r = (1.5 * np.exp(-lin_err / 0.004) + 0.8 * np.exp(-yaw_err / 0.1) + 0.5 * upright + 0.3
                 - 100.0 * (z - self.stand_h) ** 2 * (1 - moving * 0.5)
                 - 0.5 * v[2] ** 2 - 0.05 * float(w[0] ** 2 + w[1] ** 2)
                 - 0.01 * rate - 0.02 * torque_sq - 2e-5 * float(np.sum(qd ** 2))
                 + 1.0 * air_rew - 0.5 * foot_vel
                 - 0.3 * float(np.sum(contact) == 0) * (1 - moving))
            if self.task == "stand":
                r -= 0.5 * float(np.sum((q - self.default) ** 2))
            terminated = bool(upright < 0.5 or z < 0.55 * self.stand_h)
            if terminated:
                r -= 5.0
        self.last_action = a
        truncated = self.steps >= self.max_steps
        return self._obs(), float(r) * CONTROL_DT * 10, terminated, truncated, info

    def render(self):
        if self.renderer is None:
            self.renderer = mujoco.Renderer(self.m, 480, 640)
            self.cam = mujoco.MjvCamera()
            self.cam.distance, self.cam.azimuth, self.cam.elevation = 0.7, 135, -12
        self.cam.lookat[:] = [self.d.qpos[0], self.d.qpos[1], 0.12]
        self.renderer.update_scene(self.d, self.cam)
        return self.renderer.render()
