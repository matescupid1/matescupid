"""Scripted get-up from lying face down, using the arms. Reports torque peaks and result."""
import os, sys
import platform
if platform.system() == "Linux":
    os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np, mujoco, imageio
m = mujoco.MjModel.from_xml_path("momoo.xml"); d = mujoco.MjData(m)
TORQUE = 2.94
act = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i): i for i in range(m.nu)}

def sym(**kw):
    q = {}
    for k, v in kw.items():
        for s in "RL":
            sign = -1 if (k in ("shoulder_roll", "hip_roll") and s == "R") else 1
            q[f"{s}_{k}"] = v * sign
    return q

# keyframes: (seconds to reach, pose)
K = [
    (0.6, sym(shoulder_pitch=0.0, elbow=0.0)),
    (0.8, sym(shoulder_pitch=-1.4, shoulder_roll=0.15, elbow=0.0)),                    # hands under shoulders
    (0.8, sym(shoulder_pitch=-1.4, shoulder_roll=0.15, hip_pitch=-1.7, knee=2.2, ankle=0.6)),  # tuck legs
    (1.0, sym(shoulder_pitch=-2.3, shoulder_roll=0.15, hip_pitch=-1.9, knee=2.2, ankle=0.9)),  # push back over feet
    (1.2, sym(shoulder_pitch=-0.6, shoulder_roll=0.15, hip_pitch=-1.2, knee=1.9, ankle=-0.7)), # squat
    (1.5, sym(shoulder_pitch=0.0, shoulder_roll=0.15, hip_pitch=-0.18, knee=0.35, ankle=-0.17)),  # stand
    (1.5, sym(shoulder_pitch=0.0, shoulder_roll=0.15, hip_pitch=-0.18, knee=0.35, ankle=-0.17)),
]

# start lying face down
mujoco.mj_resetData(m, d)
d.qpos[2] = 0.07
d.qpos[3:7] = [np.cos(np.pi / 4), 0, np.sin(np.pi / 4), 0]   # pitch forward 90 deg
for _ in range(400): mujoco.mj_step(m, d)

renderer = mujoco.Renderer(m, 480, 640)
cam = mujoco.MjvCamera(); cam.lookat[:] = [0, 0, 0.15]; cam.distance, cam.azimuth, cam.elevation = 1.2, 110, -15
frames, peak = [], np.zeros(m.nu)
prev = {k: 0.0 for k in act}
for dur, tgt in K:
    full = {k: tgt.get(k, 0.0) for k in act}
    n = int(dur / m.opt.timestep)
    for i in range(n):
        a = min(1.0, i / (0.8 * n))
        for k, idx in act.items():
            d.ctrl[idx] = prev[k] * (1 - a) + full[k] * a
        mujoco.mj_step(m, d)
        peak = np.maximum(peak, np.abs(d.actuator_force))
        if i % 20 == 0:
            cam.lookat[:2] = d.qpos[:2]
            renderer.update_scene(d, cam); frames.append(renderer.render())
    prev = full
imageio.mimsave("getup.mp4", frames, fps=25)
up = 1 - 2 * (d.qpos[4] ** 2 + d.qpos[5] ** 2)   # cos of tilt
print(f"final torso height {d.qpos[2]:.3f} m, uprightness {up:.2f} (1 = perfectly upright)")
print("SUCCESS" if d.qpos[2] > 0.22 and up > 0.9 else "FAILED")
for r, n in sorted(((peak[i] / TORQUE, n) for n, i in act.items()), reverse=True)[:8]:
    print(f"   {n:18s} peak {peak[act[n]]:.2f} N*m ({r * 100:.0f}% of stall)")
