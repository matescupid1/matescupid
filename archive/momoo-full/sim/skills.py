"""
Momoo skill library.

Three kinds of skills:
  stand / walk / getup      - built-in learning tasks
  motion skills             - a list of keyframes (poses over time). Momoo learns to
                              perform the motion smoothly while keeping its balance.
  your own skills           - make them with record.py (teach by showing); they are
                              saved as JSON files in skills/ and show up here automatically.

Joint names: neck_yaw, neck_pitch, {R,L}_shoulder_pitch, {R,L}_shoulder_roll, {R,L}_elbow,
             {R,L}_hip_yaw, {R,L}_hip_roll, {R,L}_hip_pitch, {R,L}_knee, {R,L}_ankle
Directions (radians):
  shoulder_pitch  negative = arm swings forward / up   (-3.0 = straight up)
  shoulder_roll   L positive / R negative = arm out to the side
  elbow           negative = bend
  neck_pitch      positive = look down,  neck_yaw positive = look left
  hip_pitch       negative = lean forward / lift thigh
"""
import glob
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
BUILTIN_TASKS = ("stand", "walk", "getup")


def both(**kw):
    """Same value on both sides (roll mirrored automatically)."""
    out = {}
    for k, v in kw.items():
        if k.endswith("shoulder_roll") or k.endswith("hip_roll"):
            out[f"L_{k}"], out[f"R_{k}"] = v, -v
        else:
            out[f"L_{k}"], out[f"R_{k}"] = v, v
    return out


def crouch(knee):
    return both(knee=knee, hip_pitch=-knee / 2, ankle=-knee / 2)


# Each motion: description, keyframes [(time_s, {joint: angle})]. Joints not listed
# stay in the normal standing pose. "loop": repeat the motion during training.
MOTIONS = {
    "wave": dict(desc="wave hello with the right hand", loop=True, keys=[
        (0.0, {}),
        (0.6, {"R_shoulder_roll": -1.4, "R_elbow": -0.4}),
        (0.9, {"R_shoulder_roll": -1.4, "R_elbow": -1.3}),
        (1.2, {"R_shoulder_roll": -1.4, "R_elbow": -0.4}),
        (1.5, {"R_shoulder_roll": -1.4, "R_elbow": -1.3}),
        (1.8, {"R_shoulder_roll": -1.4, "R_elbow": -0.4}),
        (2.4, {}),
    ]),
    "nod_yes": dict(desc="nod the head yes", loop=True, keys=[
        (0.0, {}), (0.3, {"neck_pitch": 0.35}), (0.6, {"neck_pitch": -0.1}),
        (0.9, {"neck_pitch": 0.35}), (1.2, {"neck_pitch": -0.1}), (1.5, {}),
    ]),
    "shake_no": dict(desc="shake the head no", loop=True, keys=[
        (0.0, {}), (0.3, {"neck_yaw": 0.6}), (0.6, {"neck_yaw": -0.6}),
        (0.9, {"neck_yaw": 0.6}), (1.2, {"neck_yaw": -0.6}), (1.5, {}),
    ]),
    "look_around": dict(desc="look left, right and up", loop=True, keys=[
        (0.0, {}), (0.8, {"neck_yaw": 1.0}), (1.6, {"neck_yaw": 1.0, "neck_pitch": -0.3}),
        (2.4, {"neck_yaw": -1.0, "neck_pitch": -0.3}), (3.2, {"neck_yaw": -1.0}), (4.0, {}),
    ]),
    "bow": dict(desc="polite bow", loop=True, keys=[
        (0.0, {}),
        (1.0, {**both(hip_pitch=-0.7, shoulder_pitch=-0.3), "neck_pitch": 0.3}),
        (1.8, {**both(hip_pitch=-0.7, shoulder_pitch=-0.3), "neck_pitch": 0.3}),
        (2.8, {}),
    ]),
    "squat": dict(desc="deep squat and stand up", loop=True, keys=[
        (0.0, {}), (1.2, {**crouch(1.5), **both(shoulder_pitch=-1.3)}),
        (1.8, {**crouch(1.5), **both(shoulder_pitch=-1.3)}), (3.0, {}),
    ]),
    "cheer": dict(desc="both arms up in the air", loop=True, keys=[
        (0.0, {}), (0.7, both(shoulder_pitch=-2.9, elbow=0.0)),
        (1.0, both(shoulder_pitch=-2.9, elbow=-0.5)), (1.3, both(shoulder_pitch=-2.9, elbow=0.0)),
        (2.0, {}),
    ]),
    "point": dict(desc="point forward with the right arm", loop=True, keys=[
        (0.0, {}), (0.7, {"R_shoulder_pitch": -1.5, "R_elbow": 0.0}),
        (1.7, {"R_shoulder_pitch": -1.5, "R_elbow": 0.0, "neck_yaw": -0.2}), (2.4, {}),
    ]),
    "dance": dict(desc="side-to-side dance with arm swings", loop=True, keys=[
        (0.0, {}),
        (0.5, {**both(hip_roll=0.10), "L_shoulder_pitch": -0.8, "R_shoulder_pitch": 0.4, "neck_yaw": 0.3}),
        (1.0, {}),
        (1.5, {**both(hip_roll=-0.10), "R_shoulder_pitch": -0.8, "L_shoulder_pitch": 0.4, "neck_yaw": -0.3}),
        (2.0, {}),
        (2.5, {**crouch(0.8), **both(shoulder_roll=0.8)}),
        (3.0, {}),
    ]),
}


def load_custom():
    out = {}
    for f in glob.glob(os.path.join(HERE, "skills", "*.json")):
        with open(f) as fh:
            spec = json.load(fh)
        out[os.path.splitext(os.path.basename(f))[0]] = dict(
            desc=spec.get("desc", "custom skill"), loop=spec.get("loop", True),
            keys=[(k["t"], k["pose"]) for k in spec["keys"]])
    return out


def all_skills():
    sk = {t: dict(desc={"stand": "balance and recover from pushes",
                        "walk": "walk on command (arrow keys)",
                        "getup": "get up after falling"}[t]) for t in BUILTIN_TASKS}
    sk.update(MOTIONS)
    sk.update(load_custom())
    return sk


def get_motion(name):
    m = {**MOTIONS, **load_custom()}
    if name not in m:
        raise KeyError(f"unknown skill '{name}'. Known: {', '.join(all_skills())}")
    return m[name]
