"""
Momoo Mini skill library.

  stand / walk / getup   built-in learning tasks
  motion skills          keyframes (poses over time); Momoo Mini learns to do them
                         while keeping its balance
  your own skills        record them with record.py (saved in skills/*.json), or the
                         Hub writes them when Momoo Mini decides to learn something new

Joints (which exist depends on the spec in cad/momoo_gen.py; missing ones are skipped):
  neck_yaw, neck_pitch, {R,L}_shoulder_pitch, {R,L}_shoulder_roll, {R,L}_hip_yaw,
  {R,L}_hip_roll, {R,L}_hip_pitch, {R,L}_knee, {R,L}_ankle_pitch, {R,L}_ankle_roll
Directions (radians): neck_pitch + = look down, neck_yaw + = look left,
  shoulder_pitch - = arm forward/up (-3 = straight up), shoulder_roll L+/R- = arm out,
  hip_roll / ankle_roll L+/R- = leg out, hip_pitch - = lean forward / lift thigh
The standing pose is all joints at 0.
"""
import glob
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
BUILTIN_TASKS = ("stand", "walk", "getup")


def both(**kw):
    out = {}
    for k, v in kw.items():
        if k.endswith(("hip_roll", "ankle_roll", "shoulder_roll")):
            out[f"L_{k}"], out[f"R_{k}"] = v, -v
        else:
            out[f"L_{k}"], out[f"R_{k}"] = v, v
    return out


def crouch(a):
    return both(hip_pitch=-a, knee=a * 1.6, ankle_pitch=-a * 0.6)


MOTIONS = {
    "nod_yes": dict(desc="nod yes", loop=True, keys=[
        (0.0, {}), (0.3, {"neck_pitch": 0.4}), (0.6, {"neck_pitch": -0.1}),
        (0.9, {"neck_pitch": 0.4}), (1.2, {"neck_pitch": -0.1}), (1.5, {})]),
    "shake_no": dict(desc="shake head no", loop=True, keys=[
        (0.0, {}), (0.3, {"neck_yaw": 0.7}), (0.6, {"neck_yaw": -0.7}),
        (0.9, {"neck_yaw": 0.7}), (1.2, {"neck_yaw": -0.7}), (1.5, {})]),
    "look_around": dict(desc="curious look around", loop=True, keys=[
        (0.0, {}), (0.8, {"neck_yaw": 1.1}), (1.6, {"neck_yaw": 1.1, "neck_pitch": -0.35}),
        (2.4, {"neck_yaw": -1.1, "neck_pitch": -0.35}), (3.2, {"neck_yaw": -1.1}), (4.0, {})]),
    "happy_dance": dict(desc="happy side-to-side wiggle", loop=True, keys=[
        (0.0, {}),
        (0.4, {**both(hip_roll=0.06, ankle_roll=-0.06), "neck_yaw": 0.4, "neck_pitch": -0.15, "L_shoulder_pitch": -1.0}),
        (0.8, {}),
        (1.2, {**both(hip_roll=-0.06, ankle_roll=0.06), "neck_yaw": -0.4, "neck_pitch": -0.15, "R_shoulder_pitch": -1.0}),
        (1.6, {}),
        (2.0, crouch(0.35)), (2.4, {})]),
    "bow": dict(desc="little bow", loop=True, keys=[
        (0.0, {}), (0.8, {**both(hip_pitch=-0.5, ankle_pitch=0.15, shoulder_pitch=-0.4), "neck_pitch": 0.4}),
        (1.5, {**both(hip_pitch=-0.5, ankle_pitch=0.15, shoulder_pitch=-0.4), "neck_pitch": 0.4}), (2.3, {})]),
    "squat": dict(desc="squat down and up", loop=True, keys=[
        (0.0, {}), (1.0, crouch(0.6)), (1.5, crouch(0.6)), (2.5, {})]),
    "wave": dict(desc="wave hello", loop=True, keys=[
        (0.0, {}), (0.5, {"R_shoulder_pitch": -2.6, "R_shoulder_roll": -0.3}),
        (0.8, {"R_shoulder_pitch": -2.6, "R_shoulder_roll": -0.9}),
        (1.1, {"R_shoulder_pitch": -2.6, "R_shoulder_roll": -0.3}),
        (1.4, {"R_shoulder_pitch": -2.6, "R_shoulder_roll": -0.9}), (2.0, {})]),
    "cheer": dict(desc="both arms up", loop=True, keys=[
        (0.0, {}), (0.6, both(shoulder_pitch=-2.9)), (0.9, both(shoulder_pitch=-2.9, shoulder_roll=0.4)),
        (1.2, both(shoulder_pitch=-2.9)), (1.8, {})]),
    "point": dict(desc="point forward", loop=True, keys=[
        (0.0, {}), (0.6, {"R_shoulder_pitch": -1.5}), (1.6, {"R_shoulder_pitch": -1.5, "neck_yaw": -0.2}), (2.2, {})]),
    "hug_me": dict(desc="arms open for a hug", loop=True, keys=[
        (0.0, {}), (0.7, both(shoulder_pitch=-1.3, shoulder_roll=0.9)), (1.6, both(shoulder_pitch=-1.3, shoulder_roll=0.9)), (2.2, {})]),
    "sleepy": dict(desc="droop the head, sway, wake up", loop=True, keys=[
        (0.0, {}), (1.0, {"neck_pitch": 0.5, **crouch(0.2)}), (1.6, {"neck_pitch": 0.5, **crouch(0.2)}),
        (1.9, {"neck_pitch": -0.2}), (2.5, {})]),
}


def load_custom():
    out = {}
    for f in glob.glob(os.path.join(HERE, "skills", "*.json")):
        with open(f) as fh:
            spec = json.load(fh)
        out[os.path.splitext(os.path.basename(f))[0]] = dict(
            desc=spec.get("desc", "custom skill"), loop=spec.get("loop", True),
            interp=spec.get("interp", "smooth"), cmd=spec.get("cmd"),
            keys=[(k["t"], k["pose"]) for k in spec["keys"]])
    return out


def all_skills():
    sk = {t: dict(desc={"stand": "balance and recover from pushes", "walk": "walk on command",
                        "getup": "get up after falling"}[t]) for t in BUILTIN_TASKS}
    sk.update(MOTIONS)
    sk.update(load_custom())
    return sk


def get_motion(name):
    m = {**MOTIONS, **load_custom()}
    if name not in m:
        raise KeyError(f"unknown skill '{name}'. Known: {', '.join(all_skills())}")
    return m[name]
