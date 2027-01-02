"""
Momoo Pocket learning environment (Gymnasium + MuJoCo).

Skills (see skills.py)
  stand    - keep balance, survive pushes
  walk     - follow a commanded speed (forward / back / turn). Starts from a simple shuffle
             rhythm (GAIT) and learns the corrections that make it steady.
  <motion> - any keyframe motion (wave, dance, ... or an imported animation)

MG90S servos cannot report their position, so the brain only gets what the real robot has:
tilt (gravity direction), gyro, its own last actions, the command and a clock, for the last
3 control steps. The simulator adds what will be wrong on a real robot: servo delay, uneven
servo strength, calibration errors of a few degrees, sensor noise, slippery floors, pushes.
"""
import json
import os

import gymnasium as gym
import mujoco
import numpy as np
from gymnasium import spaces

from skills import BUILTIN_TASKS, GETUPS, get_motion

HERE = os.path.dirname(os.path.abspath(__file__))
CONTROL_DT = 0.02            # 50 Hz, the servo frame rate
HISTORY = 3
SOFT = 0.05                 # how fast the rhythm follows a new command (share per step)
V_MAX, W_MAX = 0.06, 0.3     # command that means "full speed" (m/s, rad/s)
LOWPASS = 0.5                # servo targets are smoothed by this much every step
# walking rhythm: frequency (Hz), leg swing, ankle rock (rad), outward ankle lean (rad), ankle phase (rad),
# hold (how long it stays leaned over one foot), turn (leg swing for turning), off (legs a little forward or back),
# pivot and shift (ankle rock and its timing when turning on the spot)
GAIT = json.load(open(os.path.join(HERE, "gait.json"))) if os.path.exists(os.path.join(HERE, "gait.json")) else \
    dict(freq=2.33, hip=0.26, ankle=0.055, lean=-0.008, phase=-1.65, hold=1.09, turn=-0.17, off=-0.04, pivot=0.1, shift=0.16)


def steer(s, w):
    """Wish (-1..1 forward, -1..1 left) -> command. With its feet this close together Momoo cannot turn
    on the spot, so every turn is a small walking curve (the robot's drive() does the same)."""
    s, w = float(np.clip(s, -0.8, 1)), float(np.clip(w, -0.55, 0.55))
    if s < -0.1 or abs(w) < 0.08:
        w = 0.0
    else:
        s = float(np.clip(s, 0.45, 0.6))
    return np.array([s * V_MAX, 0.0, w * W_MAX])


class MomooEnv(gym.Env):
    metadata = {"render_modes": ["rgb_array"], "render_fps": 50}

    def __init__(self, task="walk", model_path=None, randomize=True, seed=None, fast=True):
        self.task, self.randomize = task, randomize
        self.m = mujoco.MjModel.from_xml_path(model_path or os.path.join(HERE, "momoo_pocket.xml"))
        if fast:
            self.m.opt.timestep = 0.004
        self.d = mujoco.MjData(self.m)
        self.frame_skip = int(round(CONTROL_DT / self.m.opt.timestep))
        self.rng = np.random.default_rng(seed)
        self.nu = self.m.nu
        self.act_names = [mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_ACTUATOR, i) for i in range(self.nu)]
        self.idx = {n: i for i, n in enumerate(self.act_names)}
        jids = self.m.actuator_trnid[:, 0]
        self.qadr, self.vadr = self.m.jnt_qposadr[jids], self.m.jnt_dofadr[jids]
        self.jrange = self.m.jnt_range[jids].copy()
        self.default = np.zeros(self.nu)
        self.stand_h = json.load(open(os.path.join(HERE, "robot_description.json")))["stand_height"] / 1000
        self.legs = [self.idx[n] for n in ("L_hip_pitch", "R_hip_pitch", "L_ankle_roll", "R_ankle_roll")]

        self.motion = None
        if task not in BUILTIN_TASKS:
            spec = get_motion(task)
            times = np.array([k[0] for k in spec["keys"]], dtype=float)
            poses = []
            for _, pose in spec["keys"]:
                q = self.default.copy()
                for j, v in pose.items():
                    if j in self.idx:
                        q[self.idx[j]] = v
                poses.append(np.clip(q, self.jrange[:, 0], self.jrange[:, 1]))
            self.motion = dict(t=times, q=np.array(poses), T=float(times[-1]), loop=spec.get("loop", True),
                               interp=spec.get("interp", "smooth"), cmd=spec.get("cmd"))
        self.travel = bool(self.motion and self.motion["cmd"])
        self.gait = dict(GAIT)
        # arms and head follow the reference; the learned correction is for balance
        self.action_scale = np.full(self.nu, 0.25)
        self.getup = task.rstrip("2") if task in GETUPS else None   # "..2" is a second way from the same position
        if self.getup:
            self.action_scale[:] = 0.5                   # getting up is a fight: more freedom for the learned part
        self.action_scale[self.idx["neck_yaw"]] = 0.0

        self.sole = [mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_GEOM, f"{s}_sole") for s in "RL"]
        self.imu = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, "imu")
        self._mass0, self._ipos0 = self.m.body_mass.copy(), self.m.body_ipos.copy()
        self._gain0 = self.m.actuator_gainprm[:, 0].copy()
        self._force0 = self.m.actuator_forcerange.copy()
        self._fric0 = self.m.geom_friction[:, 0].copy()
        self._damp0 = self.m.dof_damping.copy()

        self.frame = 6 + self.nu
        self.observation_space = spaces.Box(-np.inf, np.inf, (self.frame * HISTORY + 2 + 2,), np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, (self.nu,), np.float32)
        if self.motion and not self.travel:
            self.max_steps = int((self.motion["T"] * (2 if self.motion["loop"] else 1) + 1.0) / CONTROL_DT)
        else:
            self.max_steps = 750
        self.renderer = None
        self.gait_phase = 0.0

    # ------------------------------------------------------------------ reference
    def _moving(self):
        return float(np.clip((abs(self.cmd[0]) / V_MAX + abs(self.cmd[2]) / W_MAX) * 2.5, 0, 1)) if hasattr(self, "cmd") else 0.0

    def reference(self, t):
        if self.task == "walk":
            g, q = self.gait, self.default.copy()
            c = self.cmd_soft                               # soft starts and stops
            s, w = c[0] / V_MAX, c[2] / W_MAX
            mv = float(np.clip((abs(c[0]) / V_MAX + abs(c[2]) / W_MAX) * 2.5, 0, 1))
            ph = self.gait_phase + 2 * np.pi * g["freq"] * (t - self.t)
            k = abs(w) / max(1e-3, abs(s) + abs(w))                # 0 = walking, 1 = turning on the spot
            si, sa = (np.tanh(g["hold"] * np.sin(p)) / np.tanh(g["hold"]) for p in (ph, ph + g["phase"] + g["shift"] * k))
            rock = g["ankle"] + (g["pivot"] - g["ankle"]) * k
            q[self.idx["L_hip_pitch"]] = -(g["hip"] * s - g["turn"] * w) * si + g["off"] * mv
            q[self.idx["R_hip_pitch"]] = (g["hip"] * s + g["turn"] * w) * si + g["off"] * mv
            q[self.idx["L_ankle_roll"]] = mv * (rock * sa + g["lean"])
            q[self.idx["R_ankle_roll"]] = mv * (rock * sa - g["lean"])
            q[self.idx["L_shoulder_pitch"]] = 0.4 * s * si
            q[self.idx["R_shoulder_pitch"]] = -0.4 * s * si
            q[self.idx["neck_yaw"]] = -self.head                # the head stays forward while the body swings
            return q
        if self.motion is None:
            return self.default
        mt = self.motion
        tt = t % mt["T"] if mt["loop"] else min(t, mt["T"])
        i = int(np.clip(np.searchsorted(mt["t"], tt, side="right") - 1, 0, len(mt["t"]) - 2))
        t0, t1 = mt["t"][i], mt["t"][i + 1]
        a = 0.0 if t1 <= t0 else float(np.clip((tt - t0) / (t1 - t0), 0, 1))
        if mt["interp"] != "linear":
            a = 0.5 - 0.5 * np.cos(np.pi * a)
        return mt["q"][i] * (1 - a) + mt["q"][i + 1] * a

    def _phase(self):
        if self.motion:
            return 2 * np.pi * (self.t % self.motion["T"]) / self.motion["T"]
        return self.gait_phase

    # ------------------------------------------------------------------ sensors
    def _gravity_body(self):
        return self.d.site_xmat[self.imu].reshape(3, 3).T @ np.array([0.0, 0.0, -1.0])

    def _gyro(self):
        return self.d.qvel[3:6].copy()          # MuJoCo already gives this in the body frame

    def _yaw_frame_vel(self):
        q = self.d.qpos[3:7]
        yaw = np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
        c, s = np.cos(yaw), np.sin(yaw)
        v = self.d.qvel[0:3]
        return np.array([c * v[0] + s * v[1], -s * v[0] + c * v[1], v[2]])

    def _foot_contacts(self):
        return np.array([self.d.geom_xpos[g][2] < 0.0025 for g in self.sole], dtype=float)

    def _sense(self):
        n = 1.0 if self.randomize else 0.0
        g = self._gravity_body() + self.tilt_bias + self.rng.normal(0, 0.015 * n, 3)
        w = self._gyro() + self.rng.normal(0, 0.06 * n, 3)
        return np.concatenate([g, w * 0.25, self.last_action])

    def _obs(self):
        ph, on = self._phase(), 1.0 if self.motion else self._moving() if self.task == "walk" else 0.0
        return np.concatenate([*self.hist, [self.cmd[0] / V_MAX, self.cmd[2] / W_MAX],
                               [on * np.sin(ph), on * np.cos(ph)]]).astype(np.float32)

    # ------------------------------------------------------------------ randomisation
    def _randomize(self):
        r, n = self.rng, self.nu
        self.delay, self.offset, self.tilt_bias = 2, np.zeros(n), np.zeros(3)
        if not self.randomize:
            return
        self.m.body_mass[:] = self._mass0 * r.uniform(0.85, 1.15, self.m.nbody)
        self.m.body_ipos[1] = self._ipos0[1] + r.uniform(-0.004, 0.004, 3)
        self.m.actuator_gainprm[:, 0] = self._gain0 * r.uniform(0.7, 1.3, n)
        self.m.actuator_biasprm[:, 1] = -self.m.actuator_gainprm[:, 0]
        self.m.actuator_forcerange[:] = self._force0 * r.uniform(0.75, 1.2, (n, 1))
        self.m.dof_damping[6:] = self._damp0[6:] * r.uniform(0.8, 1.3)
        self.m.geom_friction[:, 0] = self._fric0 * r.uniform(0.45, 1.3)
        self.delay = int(r.integers(1, 7))                  # 4 - 24 ms
        self.offset = r.normal(0, 0.025, n).clip(-0.06, 0.06)
        self.tilt_bias = r.normal(0, 0.015, 3)
        for k in ("freq", "hip", "ankle", "pivot"):
            self.gait[k] = GAIT[k] * r.uniform(0.88, 1.12)   # the real robot tunes these itself later

    def _sample_cmd(self):
        if self.travel:
            return np.array(self.motion["cmd"], dtype=float)
        if self.task != "walk" or self.rng.random() < 0.12:
            return np.zeros(3)
        k = self.rng.random()
        if k < 0.35:
            return steer(self.rng.uniform(0.5, 1), 0)
        if k < 0.5:
            return steer(-self.rng.uniform(0.4, 0.8), 0)
        return steer(self.rng.uniform(0.4, 0.65), self.rng.choice([-1, 1]) * self.rng.uniform(0.25, 0.6))

    # ------------------------------------------------------------------ gym API
    def reset(self, seed=None, options=None):
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        mujoco.mj_resetData(self.m, self.d)
        self._randomize()
        self.cmd = np.zeros(3)
        self.t = 0.0
        if self.motion and self.randomize and not self.getup:          # getting up always starts at the beginning
            self.t = float(self.rng.uniform(0, self.motion["T"])) if self.travel or self.rng.random() < 0.3 else 0.0
        self.gait_phase = float(self.rng.uniform(0, 2 * np.pi)) if self.randomize else 0.0
        self.cmd = self._sample_cmd()
        self.cmd_soft, self.head, self.w_last = np.zeros(3), 0.0, np.zeros(3)
        self.target = self.reference(self.t).copy() if self.motion else self.default.copy()
        self.d.qpos[self.qadr] = self.target + self.offset
        self.d.qpos[2] = self.stand_h + 0.001
        self.d.ctrl[:] = self.target + self.offset
        mujoco.mj_forward(self.m, self.d)
        for _ in range(15):
            mujoco.mj_step(self.m, self.d)
        if self.getup:
            self._lie_down()
        self.steps = 0
        self.last_action = np.zeros(self.nu)
        self.hist = [self._sense()] * HISTORY
        self.next_push = self.t + (1e9 if self.getup else self.rng.uniform(1.5, 4.0))
        return self._obs(), {}

    def _lie_down(self):
        """Dropped on the floor in the position this skill starts from."""
        q0 = {"getup_front": (1, 0, 1, 0), "getup_back": (1, 0, -1, 0), "roll_left": (1, -1, 0, 0), "roll_right": (1, 1, 0, 0)}[self.getup]
        want = {"getup_front": (0, -1), "getup_back": (0, 1), "roll_left": (1, -1), "roll_right": (1, 1)}[self.getup]
        n = 1.0 if self.randomize else 0.0
        for _ in range(8):
            self.d.qvel[:] = 0
            q = np.array(q0) / np.sqrt(2) + self.rng.normal(0, 0.05 * n, 4)
            self.d.qpos[:3], self.d.qpos[3:7] = (0, 0, 0.08), q / np.linalg.norm(q)
            self.d.qpos[self.qadr] = self.rng.uniform(-0.3, 0.3, self.nu) * n
            self.d.ctrl[:] = self.d.qpos[self.qadr]
            for _ in range(200):
                mujoco.mj_step(self.m, self.d)
            if -self._gravity_body()[want[0]] * want[1] > 0.7:
                break
        self.target = self.default.copy()

    def step(self, action):
        a = np.clip(action, -1, 1)
        self.cmd_soft = self.cmd_soft + (self.cmd - self.cmd_soft) * SOFT
        self.head = float(np.clip(0.97 * self.head + (self.hist[-1][5] / 0.25 - self.cmd_soft[2]) * CONTROL_DT, -0.6, 0.6))
        ref = self.reference(self.t + CONTROL_DT)
        goal = np.clip(ref + a * self.action_scale, self.jrange[:, 0], self.jrange[:, 1])
        old, self.target = self.target, self.target + (goal - self.target) * LOWPASS
        torque_sq = 0.0
        for k in range(self.frame_skip + 0):
            self.d.ctrl[:] = (self.target if k >= self.delay - 2 else old) + self.offset
            mujoco.mj_step(self.m, self.d)
            torque_sq += float(np.sum((self.d.actuator_force / 0.15) ** 2)) / self.frame_skip
        self.t += CONTROL_DT
        self.gait_phase = (self.gait_phase + 2 * np.pi * self.gait["freq"] * CONTROL_DT) % (2 * np.pi)
        self.steps += 1
        if self.randomize and self.t > self.next_push:
            self.d.qvel[0:2] += self.rng.uniform(-0.09, 0.09, 2)
            self.next_push = self.t + self.rng.uniform(1.5, 4.0)
        if self.task == "walk" and self.steps % 200 == 0:
            self.cmd = self._sample_cmd()

        up = -self._gravity_body()[2]
        v, w = self._yaw_frame_vel(), self._gyro()
        # average speed over about one stride: a shuffle rocks back and forth inside each step
        k = 0.03
        self.v_avg = v[:2] * k + (1 - k) * (self.v_avg if self.steps > 1 else self.cmd[:2])
        self.w_avg = w[2] * k + (1 - k) * (self.w_avg if self.steps > 1 else self.cmd[2])
        contact = self._foot_contacts()
        rate = float(np.sum((a - self.last_action) ** 2))
        info = {"speed": float(v[0]), "turn": float(w[2]), "wobble": w}
        r = 0.4 + 0.5 * up - 0.03 * rate - 0.01 * torque_sq - 0.01 * float(np.sum(a ** 2))
        if self.task == "walk":
            e = ((self.v_avg[0] - self.cmd[0]) / V_MAX) ** 2 + (self.v_avg[1] / V_MAX) ** 2 * 0.5
            r += 1.5 * np.exp(-e / 0.3) + 1.0 * np.exp(-((self.w_avg - self.cmd[2]) / W_MAX) ** 2 / 0.06)
            if abs(self.cmd[0]) > 1e-6:          # share of the asked speed and turn that it really reaches
                r += 2.0 * np.clip(self.v_avg[0] / self.cmd[0], -0.5, 1)
            if abs(self.cmd[2]) > 1e-6:
                r += 2.0 * np.clip(self.w_avg / self.cmd[2], -0.5, 1)
            r -= 0.05 * float(w[0] ** 2 + w[1] ** 2) + 0.03 * float((w[2] - self.cmd[2]) ** 2)      # glide, do not wobble
            r -= 0.07 * rate + 3e-5 * float(np.sum((w - self.w_last) ** 2)) / CONTROL_DT ** 2 * CONTROL_DT
            self.w_last = w.copy()
            if self._moving() < 0.1:
                r -= 0.3 * (2 - contact.sum())
        elif self.motion is not None:
            err = self.d.qpos[self.qadr] - self.reference(self.t)
            track = float(np.exp(-np.sum(err ** 2) / 0.3))
            info["tracking"] = track
            r += 2.0 * track - 0.03 * float(w[0] ** 2 + w[1] ** 2)
            if self.travel:
                r += 1.5 * np.exp(-((self.v_avg[0] - self.cmd[0]) / V_MAX) ** 2 / 0.3)
        else:
            r += 1.0 * np.exp(-20 * float(np.sum((self.d.qpos[self.qadr] - self.default) ** 2)))
            r -= 0.05 * float(w[0] ** 2 + w[1] ** 2) + 2.0 * float(v[0] ** 2 + v[1] ** 2)
        terminated = bool(up < 0.6) and not self.getup
        if self.getup:
            h = float(np.clip(self.d.qpos[2] / self.stand_h, 0, 1))
            good = self._gravity_body()[0] if self.getup.startswith("roll") else max(up, 0) * h + 0.3 * up
            late = self.t > self.motion["T"]
            r = (3.0 if late else 1.0) * good - 0.02 * rate - 0.01 * torque_sq
            info["up"] = float(good > 0.9)
        if terminated:
            r -= 40.0 if self.task == "walk" else 10.0
        self.last_action = a.astype(float)
        self.hist = self.hist[1:] + [self._sense()]
        return self._obs(), float(r) * 0.2, terminated, self.steps >= self.max_steps, info

    def render(self):
        if self.renderer is None:
            self.renderer = mujoco.Renderer(self.m, 480, 640)
            self.cam = mujoco.MjvCamera()
            self.cam.distance, self.cam.azimuth, self.cam.elevation = 0.45, 145, -14
        self.cam.lookat[:] = [self.d.qpos[0], self.d.qpos[1], 0.085]
        self.renderer.update_scene(self.d, self.cam)
        return self.renderer.render()
