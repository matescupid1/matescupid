"""
Turn a motion-capture / animation clip into a Momoo Pocket skill.

    python import_motion.py run.bvh run            -> skills/run.json, then: python learn.py run
    python import_motion.py dance.fbx dance        (FBX, e.g. from Mixamo: needs Blender installed)
    python import_motion.py clip.bvh name --scale 0.5 --speed 0.2 --cycle 0.45

Works with Mixamo (mixamorig:LeftUpLeg ...), CMU mocap and most BVH skeletons. The clip's
human joint angles are measured frame by frame and copied onto Momoo's joints:
  arms  shoulder pitch from the upper arm
  head  left/right turn
  legs  Momoo Pocket has no knees: a person's stride becomes a twist of the hips, and the foot
        a person stands on becomes a lean over that foot. So a run turns into a quick shuffle
        with running arms - the rhythm and the character of the clip, not its exact legs.
For looping moves (run, walk, dance) one clean cycle is cut out, its tempo is adapted to
Momoo's size and servo speed, and the forward speed of the clip becomes the skill's speed
target, so training learns to move like the clip *and* travel like it.
"""
import argparse
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
BONES = {   # Momoo's name -> regex for the source skeleton's bone
    "hips": r"^(mixamorig\d*:)?(hips|pelvis|root)$",
    "L_up": r"(left_?up_?leg|l_?thigh|leftupleg|left_?hip$|lhip$)",
    "L_knee": r"(left_?leg|l_?calf|l_?shin|leftknee|left_?knee)$",
    "L_ankle": r"(left_?foot|l_?foot|leftankle|left_?ankle)$",
    "L_toe": r"(left_?toe(_?base)?|l_?toe\d*|lefttoe)$",
    "R_up": r"(right_?up_?leg|r_?thigh|rightupleg|right_?hip$|rhip$)",
    "R_knee": r"(right_?leg|r_?calf|r_?shin|rightknee|right_?knee)$",
    "R_ankle": r"(right_?foot|r_?foot|rightankle|right_?ankle)$",
    "R_toe": r"(right_?toe(_?base)?|r_?toe\d*|righttoe)$",
    "head": r"^head$",
    "L_arm": r"(left_?arm|l_?upperarm|leftshoulder_?jnt|left_?upper_?arm)$",
    "L_elbow": r"(left_?fore_?arm|l_?forearm|left_?elbow)$",
    "R_arm": r"(right_?arm|r_?upperarm|right_?upper_?arm)$",
    "R_elbow": r"(right_?fore_?arm|r_?forearm|right_?elbow)$",
}
SERVO_SPEED = 4.5           # rad/s we allow the reference to ask for (MG90S on one LiPo cell: ~8 no-load)
ROBOT_LEG = 0.055           # hip height above the sole (m)
LEAN = 0.22                 # how far to lean over the standing foot (rad)


# ----------------------------------------------------------------------------- BVH
def rot(axis, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return {"X": np.array([[1, 0, 0], [0, c, -s], [0, s, c]]),
            "Y": np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]),
            "Z": np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])}[axis]


def read_bvh(path):
    tok = open(path).read().split()
    joints, stack, i = [], [], 0
    while tok[i] != "MOTION":
        t = tok[i]
        if t in ("ROOT", "JOINT"):
            joints.append(dict(name=tok[i + 1], parent=stack[-1] if stack else -1, offset=None, ch=[]))
            i += 2
        elif t == "End":
            joints.append(dict(name=joints[stack[-1]]["name"] + "_end", parent=stack[-1], offset=None, ch=[]))
            i += 2
        elif t == "{":
            stack.append(len(joints) - 1)
            i += 1
        elif t == "}":
            stack.pop()
            i += 1
        elif t == "OFFSET":
            joints[stack[-1]]["offset"] = np.array([float(x) for x in tok[i + 1:i + 4]])
            i += 4
        elif t == "CHANNELS":
            n = int(tok[i + 1])
            joints[stack[-1]]["ch"] = tok[i + 2:i + 2 + n]
            i += 2 + n
        else:
            i += 1
    nf = int(tok[i + 2])
    dt = float(tok[i + 5])
    vals = np.array([float(x) for x in tok[i + 6:]]).reshape(nf, -1)
    # forward kinematics -> world positions of every joint, every frame
    pos = np.zeros((nf, len(joints), 3))
    for f in range(nf):
        c = 0
        R_w = [None] * len(joints)
        for j, jt in enumerate(joints):
            R = np.eye(3)
            p = jt["offset"].copy()
            for ch in jt["ch"]:
                v = vals[f, c]
                c += 1
                if ch.endswith("position"):
                    p["XYZ".index(ch[0])] = v
                else:
                    R = R @ rot(ch[0], v)
            if jt["parent"] < 0:
                R_w[j], pos[f, j] = R, p
            else:
                P = jt["parent"]
                R_w[j] = R_w[P] @ R
                pos[f, j] = pos[f, P] + R_w[P] @ p
    # drop a rest/T-pose frame at the start (a sudden jump into the real motion)
    jump = np.linalg.norm(np.diff(pos - pos[:, :1], axis=0), axis=2).max(axis=1)
    k = 0
    while k < min(5, len(jump) - 2) and jump[k] > 5 * np.median(jump):
        k += 1
    return [j["name"] for j in joints], pos[k:], dt


def find_blender(quiet=False):
    """Blender's program path: MOMOO_BLENDER, PATH, or the usual install folders."""
    import glob
    cands = [os.environ.get("MOMOO_BLENDER", ""), shutil.which("blender") or ""]
    for root in (r"C:\Program Files\Blender Foundation", r"C:\Program Files (x86)\Steam\steamapps\common",
                 os.path.expanduser(r"~\AppData\Local\Programs")):
        cands += sorted(glob.glob(os.path.join(root, "Blender*", "blender.exe")), reverse=True)
    cands += ["/Applications/Blender.app/Contents/MacOS/Blender", "/usr/bin/blender", "/snap/bin/blender"]
    for c in cands:
        if c and os.path.isfile(c):
            return c
    if not quiet:
        sys.exit("FBX files need Blender (free from blender.org). Install it, or export the animation as BVH.")
    return None


def fbx_to_bvh(path):
    """Mixamo FBX -> BVH through Blender (runs in the background, no window)."""
    blender = find_blender()
    out = os.path.join(tempfile.mkdtemp(), "clip.bvh")
    script = (
        "import bpy\n"
        "for o in list(bpy.data.objects): bpy.data.objects.remove(o)\n"
        f"bpy.ops.import_scene.fbx(filepath={path!r}, automatic_bone_orientation=True)\n"
        "arm = [o for o in bpy.data.objects if o.type == 'ARMATURE'][0]\n"
        "bpy.context.view_layer.objects.active = arm\n"
        "arm.select_set(True)\n"
        "act = arm.animation_data.action\n"
        "s, e = (int(round(x)) for x in act.frame_range)\n"
        "sc = bpy.context.scene\n"
        "sc.frame_start, sc.frame_end = s, e\n"
        f"bpy.ops.export_anim.bvh(filepath={out!r}, frame_start=s, frame_end=e, root_transform_only=True)\n")
    res = subprocess.run([blender, "-b", "--factory-startup", "--python-expr", script], capture_output=True, text=True)
    if not os.path.exists(out):
        sys.exit("Blender could not convert the FBX:\n" + (res.stderr or res.stdout)[-1500:])
    print(f"converted {os.path.basename(path)} with Blender")
    return out


def find_bones(names):
    idx = {}
    clean = [re.sub(r"^.*:", "", n).lower() for n in names]
    for key, pat in BONES.items():
        hits = [i for i, n in enumerate(clean) if re.search(pat, n) and not n.endswith("_end")]
        if hits:
            idx[key] = hits[0]
    need = ["L_up", "L_knee", "L_ankle", "R_up", "R_knee", "R_ankle"]
    missing = [k for k in need if k not in idx]
    if missing:
        sys.exit(f"could not find leg bones {missing} in: {', '.join(names)}")
    for s in "LR":                     # toe: first child of the ankle if not matched
        if f"{s}_toe" not in idx:
            idx[f"{s}_toe"] = None
    return idx


# ----------------------------------------------------------------------------- retarget
def retarget(names, pos, dt, scale):
    idx = find_bones(names)
    up_axis = int(np.argmax(np.abs(pos[0, idx["L_up"]] - pos[0, idx["L_ankle"]])))  # legs point down
    up = np.zeros(3)
    up[up_axis] = np.sign((pos[0, idx["L_up"]] - pos[0, idx["L_ankle"]])[up_axis])
    P = lambda k: pos[:, idx[k]]
    left = P("L_up") - P("R_up")
    left -= np.outer(left @ up, up)
    left /= np.linalg.norm(left, axis=1, keepdims=True)
    fwd = np.cross(left, up)
    # smooth the body frame a little (hip markers wobble)
    k = max(1, int(0.05 / dt))
    ker = np.ones(k) / k
    for a in (fwd, left):
        for c in range(3):
            a[:, c] = np.convolve(np.pad(a[:, c], (k // 2, k - 1 - k // 2), mode="edge"), ker, "valid")
        a /= np.linalg.norm(a, axis=1, keepdims=True)

    def frame(v):  # world vectors -> (forward, left, up) of the pelvis
        return np.stack([np.sum(v * fwd, 1), np.sum(v * left, 1), v @ up], 1)

    q = {}
    leg_h = []
    for s in "LR":
        th = frame(P(f"{s}_knee") - P(f"{s}_up"))
        sh = frame(P(f"{s}_ankle") - P(f"{s}_knee"))
        leg_h.append(np.linalg.norm(th, axis=1).mean() + np.linalg.norm(sh, axis=1).mean())
        hip = -np.arctan2(th[:, 0], -th[:, 2])
        roll = np.arctan2(th[:, 1], -th[:, 2]) * (1 if s == "L" else 1)
        knee = np.arctan2(np.linalg.norm(np.cross(th, sh), axis=1), np.sum(th * sh, 1))
        if idx[f"{s}_toe"] is not None:
            ft = frame(P(f"{s}_toe") - P(f"{s}_ankle"))
            toe_up = np.arctan2(ft[:, 2], ft[:, 0])
            toe_up -= np.median(toe_up)          # relative to the clip's normal foot angle
        else:
            toe_up = np.zeros(len(hip))
        hip, knee = hip * scale, knee * scale
        q[f"{s}_hip_pitch"] = hip
        q[f"{s}_knee"] = knee
        q[f"{s}_ankle_pitch"] = -(hip + knee) - 0.5 * scale * toe_up
        roll = (roll - roll.mean()) * scale
        q[f"{s}_hip_roll"] = roll
        q[f"{s}_ankle_roll"] = -roll
    for s in "LR":
        if f"{s}_arm" in idx and f"{s}_elbow" in idx:
            a = frame(P(f"{s}_elbow") - P(f"{s}_arm"))
            q[f"{s}_shoulder_pitch"] = -np.arctan2(a[:, 0], -a[:, 2])
            side = a[:, 1] * (1 if s == "L" else -1)
            out = np.arctan2(side, np.hypot(a[:, 0], a[:, 2]))
            q[f"{s}_shoulder_roll"] = np.clip(out - 0.15, 0, None) * (1 if s == "L" else -1)
    # legs -> hip twist + lean over the standing foot
    stride = q["L_hip_pitch"] - q["R_hip_pitch"]                   # + = right leg in front
    twist = np.clip(-0.5 * stride, -0.45, 0.45)               # standing on the left foot, turning left swings the right leg forward
    low = (P("R_ankle") - P("L_ankle")) @ up                        # + = left foot is the lower one
    lean = LEAN * np.tanh(2.5 * low / max(1e-6, np.percentile(np.abs(low), 90)))
    still = np.percentile(np.abs(low), 90) < 0.04 * np.mean(leg_h)  # feet stay on the floor: no stepping
    lean = lean * 0 if still else lean
    legs_ref = q["L_hip_pitch"]
    q = {"L_hip_yaw": twist, "R_hip_yaw": twist.copy(), "L_ankle_roll": lean, "R_ankle_roll": lean.copy(),
         "L_shoulder_pitch": q.get("L_shoulder_pitch", 0 * lean), "R_shoulder_pitch": q.get("R_shoulder_pitch", 0 * lean),
         "_cycle": legs_ref}
    if "head" in idx and idx["head"] + 1 < len(names) and "L_arm" in idx:
        sh = frame(P("L_arm") - P("R_arm"))                         # shoulders turn with the upper body
        q["neck_yaw"] = np.clip(-np.arctan2(sh[:, 0], sh[:, 1]) * 0.8, -0.8, 0.8)
    root = pos[:, 0] - np.outer(pos[:, 0] @ up, up)
    speed = np.linalg.norm(root[-1] - root[0]) / (dt * (len(pos) - 1))
    return q, float(np.mean(leg_h)), speed


def best_cycle(sig, dt):
    """Find the gait period from the left hip and the start frame giving the cleanest loop."""
    x = sig - sig.mean()
    n = len(x)
    ac = np.array([np.dot(x[:n - L], x[L:]) / (n - L) for L in range(n - max(10, n // 6))])
    lo = int(0.3 / dt)                        # a human stride lasts 0.5 - 1.5 s
    if lo >= len(ac) - 2:
        return None
    period = lo + int(np.argmax(ac[lo:]))
    if ac[period] < 0.3 * ac[0]:
        return None
    errs = [abs(sig[i] - sig[i + period]) for i in range(n - period)]
    start = int(np.argmin(errs))
    return start, period


def main():
    ap = argparse.ArgumentParser(description="Animation clip -> Momoo Pocket skill")
    ap.add_argument("clip", help=".bvh (or .fbx with Blender installed)")
    ap.add_argument("name", help="skill name, e.g. run")
    ap.add_argument("--scale", type=float, default=0.5, help="how much of the human leg motion to copy (0-1)")
    ap.add_argument("--cycle", type=float, default=None, help="seconds per stride on Momoo (default: from size + servo speed)")
    ap.add_argument("--speed", type=float, default=None, help="forward speed target m/s (default: scaled from the clip)")
    ap.add_argument("--once", action="store_true", help="play the clip once (not a loop)")
    ap.add_argument("--desc", default=None)
    args = ap.parse_args()

    path = fbx_to_bvh(os.path.abspath(args.clip)) if args.clip.lower().endswith(".fbx") else args.clip
    names, pos, dt = read_bvh(path)
    q, human_leg, human_speed = retarget(names, pos, dt, args.scale)
    lim = {j["name"]: j["range"] for j in json.load(open(os.path.join(HERE, "robot_description.json")))["joints"]}
    cycle_sig = q.pop("_cycle")
    q = {k: v for k, v in q.items() if k in lim}

    cyc = None if args.once else best_cycle(cycle_sig, dt)
    if cyc:
        s0, per = cyc
        sl = slice(s0, s0 + per + 1)
        q = {k: v[sl] for k, v in q.items()}
        human_T = per * dt
        froude_T = human_T * math.sqrt(ROBOT_LEG / 0.9)        # same gait feel at Momoo size (a person leg ~0.9 m)
        peak = max(np.percentile(np.abs(np.gradient(v, human_T / per)), 95) for v in q.values())
        servo_T = human_T * peak / SERVO_SPEED                  # don't ask the servos for more
        T = args.cycle or max(froude_T, servo_T)
        # stride length scales with leg length and with how much leg swing we copy
        speed = args.speed if args.speed is not None else min(
            0.05, human_speed * human_T * (ROBOT_LEG / human_leg) * args.scale / T)
        for k in q:                                              # close the loop exactly
            q[k] = q[k] - np.linspace(0, q[k][-1] - q[k][0], len(q[k]))
        print(f"clip: {len(pos)} frames, stride {human_T:.2f} s, ~{human_speed / human_leg * 0.9:.1f} m/s")
        print(f"Momoo: stride {T:.2f} s (size says {froude_T:.2f} s, servo speed needs >= {servo_T:.2f} s), "
              f"speed target {speed:.2f} m/s")
    else:
        T, speed = len(pos) * dt, (args.speed or 0.0)
        if not args.once:
            print("no repeating cycle found - using the whole clip, played once")
        args.once = True

    n = len(next(iter(q.values())))
    nk = max(8, min(60, int(round(T / 0.02))))                  # one key per control step
    src_t = np.linspace(0, 1, n)
    key_t = np.linspace(0, 1, nk + 1 if not args.once else nk)
    keys = []
    for i, u in enumerate(key_t):
        pose = {}
        for j, v in q.items():
            lo, hi = lim[j]
            val = float(np.interp(u, src_t, v))
            pose[j] = round(float(np.clip(val, lo * 0.9, hi * 0.9)), 4)
        keys.append(dict(t=round(float(u * T), 4), pose=pose))
    spec = dict(desc=args.desc or f"{args.name} (from {os.path.basename(args.clip)})",
                loop=not args.once, interp="linear", cmd=[round(speed, 3), 0.0, 0.0] if speed else None,
                source=os.path.basename(args.clip), scale=args.scale, keys=keys)
    os.makedirs(os.path.join(HERE, "skills"), exist_ok=True)
    out = os.path.join(HERE, "skills", f"{args.name}.json")
    json.dump(spec, open(out, "w"), indent=1)
    rng = {j: (min(k["pose"][j] for k in keys), max(k["pose"][j] for k in keys)) for j in q}
    for j, (a, b) in rng.items():
        print(f"  {j:18s} {a:+.2f} .. {b:+.2f} rad")
    print(f"saved {out}\nnext:  python learn.py {args.name}     (watch live:  python watch.py {args.name})")


if __name__ == "__main__":
    main()
