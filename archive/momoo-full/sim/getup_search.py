"""Random search over get-up keyframe parameters (simple 'self-learning')."""
import os, sys, json
import platform
if platform.system() == "Linux":
    os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np, mujoco
from multiprocessing import Pool
TORQUE = 2.94
m = mujoco.MjModel.from_xml_path(os.environ.get("MODEL", "momoo.xml"))
act = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i): i for i in range(m.nu)}
STAND = dict(shoulder_pitch=0.0, shoulder_roll=0.15, hip_pitch=-0.18, knee=0.35, ankle=-0.17, elbow=0.0)

def sym(kw):
    q = {}
    for k, v in kw.items():
        for s in "RL":
            q[f"{s}_{k}"] = -v if (k in ("shoulder_roll", "hip_roll") and s == "R") else v
    return q

def keyframes(p):
    return [
        (0.5, dict(shoulder_pitch=0.0)),
        (p[0], dict(shoulder_pitch=p[1], shoulder_roll=0.15, elbow=p[2])),                         # push chest up
        (p[3], dict(shoulder_pitch=p[1], shoulder_roll=0.15, elbow=p[2], knee=2.25, hip_pitch=p[4] * 0.4, ankle=0.8)),  # knees bend first
        (p[5], dict(shoulder_pitch=p[6], shoulder_roll=0.15, elbow=0.0, knee=2.25, hip_pitch=p[4], ankle=p[7])),      # hips over knees
        (p[8], dict(shoulder_pitch=p[9], shoulder_roll=0.15, hip_pitch=p[10], knee=2.0, ankle=p[11])),              # deep squat
        (1.4, STAND), (1.2, STAND),
    ]

def simulate(p, record=False):
    d = mujoco.MjData(m)
    d.qpos[2] = 0.07
    d.qpos[3:7] = [np.cos(np.pi / 4), 0, np.sin(np.pi / 4), 0]
    for _ in range(300): mujoco.mj_step(m, d)
    prev = {k: 0.0 for k in act}; peak = np.zeros(m.nu); frames = []
    if record:
        r = mujoco.Renderer(m, 480, 640); cam = mujoco.MjvCamera()
        cam.distance, cam.azimuth, cam.elevation = 1.2, 110, -15
    for dur, tgt in keyframes(p):
        full = {k: sym(tgt).get(k, 0.0) for k in act}
        n = int(max(dur, 0.2) / m.opt.timestep)
        for i in range(n):
            a = min(1.0, i / (0.8 * n))
            for k, idx in act.items(): d.ctrl[idx] = prev[k] * (1 - a) + full[k] * a
            mujoco.mj_step(m, d)
            peak = np.maximum(peak, np.abs(d.actuator_force))
            if record and i % 20 == 0:
                cam.lookat[:] = [d.qpos[0], d.qpos[1], 0.15]; r.update_scene(d, cam); frames.append(r.render())
        prev = full
    up = 1 - 2 * (d.qpos[4] ** 2 + d.qpos[5] ** 2)
    score = d.qpos[2] * 4 + up - 0.3 * max(0, peak.max() / TORQUE - 0.85)
    return score, float(d.qpos[2]), float(up), peak, frames

LO = np.array([0.5, -2.6, -0.8, 0.5, -2.2, 0.6, -3.0, 0.3, 0.6, -1.5, -1.6, -1.0])
HI = np.array([1.2,  1.2,  0.0, 1.2, -1.0, 1.5,  1.2, 1.1, 1.5,  1.0, -0.6, -0.2])

def trial(seed):
    rng = np.random.default_rng(seed)
    p = LO + rng.random(len(LO)) * (HI - LO)
    s, h, up, peak, _ = simulate(p)
    return s, h, up, float(peak.max()), p.tolist()

if __name__ == "__main__":
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 160
    with Pool(4) as pool:
        res = pool.map(trial, range(N))
    # refine around the best 5
    best = sorted(res, reverse=True)[:5]
    ref = []
    for k, b in enumerate(best):
        for j in range(16):
            rng = np.random.default_rng(1000 + k * 100 + j)
            p = np.clip(np.array(b[4]) + rng.normal(0, 0.08, len(LO)) * (HI - LO), LO, HI)
            ref.append(p.tolist())
    with Pool(4) as pool:
        res2 = pool.map(lambda_p := None, []) if False else []
    def run_p(p):
        s, h, up, peak, _ = simulate(np.array(p)); return s, h, up, float(peak.max()), p
    with Pool(4) as pool:
        res2 = pool.map(run_p_global, ref) if False else None
    res2 = [ (lambda r: (r[0], r[1], r[2], float(r[3].max()), p))(simulate(np.array(p))) for p in ref]
    allr = sorted(res + res2, reverse=True)
    ok = [r for r in allr if r[1] > 0.22 and r[2] > 0.9]
    print(f"trials {len(allr)}, successful get-ups {len(ok)}")
    b = allr[0]
    print(f"best: height {b[1]:.3f} m, uprightness {b[2]:.2f}, peak torque {b[3]:.2f} N*m ({b[3] / TORQUE * 100:.0f}% of stall)")
    json.dump(b[4], open("getup_best.json", "w"))
    import imageio
    s, h, up, peak, frames = simulate(np.array(b[4]), record=True)
    imageio.mimsave("getup_best.mp4", frames, fps=25)
    names = list(act)
    for i in np.argsort(-peak)[:6]:
        print(f"   {names[i]:18s} {peak[i]:.2f} N*m ({peak[i] / TORQUE * 100:.0f}%)")
