"""Engineering tests for the Momoo simulation model."""
import os
import platform
if platform.system() == "Linux":
    os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np
import mujoco
import imageio

m = mujoco.MjModel.from_xml_path("momoo.xml")
d = mujoco.MjData(m)
TORQUE = 2.94
act = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i): i for i in range(m.nu)}
jid = lambda n: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)]


def pose(knee=0.0, hip=None, ankle=None, extra=None):
    q = {}
    hip = -knee / 2 if hip is None else hip
    ankle = -knee / 2 if ankle is None else ankle
    for s in "RL":
        q[f"{s}_knee"] = knee
        q[f"{s}_hip_pitch"] = hip
        q[f"{s}_ankle"] = ankle
        q[f"{s}_shoulder_roll"] = 0.15 if s == "L" else -0.15
        q[f"{s}_elbow"] = -0.3
    q.update(extra or {})
    return q


def apply(q, data=d):
    data.ctrl[:] = 0
    for k, v in q.items():
        data.ctrl[act[k]] = v


def set_qpos(q, data=d, height=None):
    mujoco.mj_resetData(m, data)
    for k, v in q.items():
        data.qpos[jid(k)] = v
    mujoco.mj_forward(m, data)
    # drop the robot so the lowest sole touches the floor
    soles = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f"{s}_sole") for s in "RL"]
    zmin = min(data.geom_xpos[g][2] for g in soles) - 0.0015
    data.qpos[2] -= zmin - 0.0005
    mujoco.mj_forward(m, data)


renderer = mujoco.Renderer(m, 480, 640)
cam = mujoco.MjvCamera()
cam.lookat[:] = [0, 0, 0.22]
cam.distance, cam.azimuth, cam.elevation = 1.1, 135, -15


def frame():
    renderer.update_scene(d, cam)
    return renderer.render()


def run(q_target, seconds, frames=None, ramp_from=None):
    peak = np.zeros(m.nu)
    steps = int(seconds / m.opt.timestep)
    for i in range(steps):
        if ramp_from is not None:
            a = min(1.0, i / (steps * 0.7))
            apply({k: ramp_from.get(k, 0) * (1 - a) + q_target.get(k, 0) * a for k in set(q_target) | set(ramp_from)})
        else:
            apply(q_target)
        mujoco.mj_step(m, d)
        peak = np.maximum(peak, np.abs(d.actuator_force))
        if frames is not None and i % 20 == 0:
            frames.append(frame())
    return peak


def report(title, peak):
    print(f"\n== {title}")
    worst = sorted(((peak[i] / TORQUE, n) for n, i in act.items()), reverse=True)[:6]
    for r, n in worst:
        flag = "  <-- OVER 80%" if r > 0.8 else ""
        print(f"   {n:18s} {peak[act[n]]:.2f} N*m  ({r * 100:4.0f}% of stall){flag}")
    print(f"   torso height {d.qpos[2]:.3f} m, upright={abs(d.qpos[4]) < 0.2 and abs(d.qpos[5]) < 0.2}")


frames = []
# 1) stand in a slight crouch
q0 = pose(knee=0.35)
set_qpos(q0)
report("1. Standing, slight crouch (4 s)", run(q0, 4.0, frames))
imageio.imwrite("test_stand.png", frame())

# 2) deep squat and back up
q1 = pose(knee=1.5)
p1 = run(q1, 3.0, frames, ramp_from=q0)
p2 = run(q0, 3.0, frames, ramp_from=q1)
report("2. Deep squat (knee 86 deg) and stand back up", np.maximum(p1, p2))
imageio.imwrite("test_squat_end.png", frame())

# 3) one-leg balance-ish: shift weight with hip roll
q2 = dict(q0, R_hip_roll=0.12, L_hip_roll=0.12, R_ankle_roll=0)
q2.pop("R_ankle_roll")
q2 = {**q0, "R_hip_roll": 0.12, "L_hip_roll": 0.12}
report("3. Weight shift sideways (hip roll 7 deg)", run(q2, 2.0, frames, ramp_from=q0))
run(q0, 1.5, frames, ramp_from=q2)

# 4) arms: hold arms straight forward (worst static load for shoulders)
q3 = {**q0, "R_shoulder_pitch": -1.57, "L_shoulder_pitch": -1.57, "R_elbow": 0, "L_elbow": 0}
report("4. Arms straight out in front", run(q3, 2.0, frames, ramp_from=q0))
run(q0, 1.0, frames, ramp_from=q3)
imageio.mimsave("test_motion.mp4", frames, fps=25)

# 5) self-collision sweep (kinematics only, no gravity effects)
print("\n== 5. Self-collision sweep across joint ranges")
d2 = mujoco.MjData(m)
problems = {}
def contact_pairs(data):
    out = set()
    for c in data.contact[: data.ncon]:
        if c.dist < -0.001:
            b1 = m.geom_bodyid[c.geom1]; b2 = m.geom_bodyid[c.geom2]
            out.add(tuple(sorted((mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b1), mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b2)))))
    return out
mujoco.mj_resetData(m, d2); d2.qpos[2] = 0.6; mujoco.mj_forward(m, d2)
baseline = contact_pairs(d2)
print("   touching already in the neutral pose:", sorted(baseline) or "none")
for j in range(1, m.njnt):
    name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j)
    lo, hi = m.jnt_range[j]
    for v in np.linspace(lo, hi, 25):
        mujoco.mj_resetData(m, d2)
        d2.qpos[2] = 0.6
        d2.qpos[m.jnt_qposadr[j]] = v
        mujoco.mj_forward(m, d2)
        for pair in contact_pairs(d2) - baseline:
            lo_hi = problems.setdefault((name, pair), [v, v])
            lo_hi[0] = min(lo_hi[0], v); lo_hi[1] = max(lo_hi[1], v)
if not problems:
    print("   no collisions found")
for (jn, pair), (a, b) in sorted(problems.items()):
    print(f"   {jn:18s} hits {pair[0]} <-> {pair[1]} at {np.degrees(a):.0f}..{np.degrees(b):.0f} deg")
