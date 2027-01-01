"""
Momoo Pocket skill library.

  stand / walk    built-in learning tasks
  motion skills   keyframes (poses over time); Momoo learns to do them without falling
  your own        skills/*.json - made by record.py, import_motion.py or the Hub

Joints: neck_yaw, {L,R}_shoulder_pitch, {L,R}_hip_yaw, {L,R}_ankle_roll  (radians)
  neck_yaw + = look left        shoulder_pitch - = arm forward/up (-2.9 = straight up)
  hip_yaw + = foot turns left   ankle_roll + on both = body leans left, over the left foot
The standing pose is all joints at 0.
"""
import glob
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
BUILTIN_TASKS = ("stand", "walk")


def arms(l, r=None):
    return {"L_shoulder_pitch": l, "R_shoulder_pitch": l if r is None else r}


def sway(a):
    """Rock the whole body sideways on both ankles."""
    return {"L_ankle_roll": a, "R_ankle_roll": a}


def twist(a):
    return {"L_hip_yaw": a, "R_hip_yaw": a}


MOTIONS = {
    "wave": dict(desc="wave hello", loop=True, keys=[
        (0.0, {}), (0.5, {"R_shoulder_pitch": -2.7, "neck_yaw": -0.25}), (0.75, {"R_shoulder_pitch": -2.1, "neck_yaw": -0.25}),
        (1.0, {"R_shoulder_pitch": -2.7, "neck_yaw": -0.1}), (1.25, {"R_shoulder_pitch": -2.1, "neck_yaw": -0.25}),
        (1.5, {"R_shoulder_pitch": -2.7, "neck_yaw": -0.25}), (2.1, {})]),
    "cheer": dict(desc="both arms up", loop=True, keys=[
        (0.0, {}), (0.45, arms(-2.8)), (0.7, arms(-2.3)), (0.95, arms(-2.8)), (1.2, arms(-2.3)), (1.7, {})]),
    "shake_no": dict(desc="shake head no", loop=True, keys=[
        (0.0, {}), (0.25, {"neck_yaw": 0.6}), (0.55, {"neck_yaw": -0.6}), (0.85, {"neck_yaw": 0.6}), (1.15, {"neck_yaw": -0.6}), (1.4, {})]),
    "look_around": dict(desc="curious look around", loop=True, keys=[
        (0.0, {}), (0.8, {"neck_yaw": 1.0}), (1.5, {"neck_yaw": 1.0}), (2.5, {"neck_yaw": -1.0}), (3.2, {"neck_yaw": -1.0}), (4.0, {})]),
    "sway": dict(desc="rock side to side", loop=True, keys=[
        (0.0, {}), (0.45, sway(0.16)), (1.0, sway(-0.16)), (1.55, sway(0.16)), (2.1, sway(-0.16)), (2.6, {})]),
    "happy_dance": dict(desc="twist and wave the arms", loop=True, keys=[
        (0.0, {}), (0.55, {**twist(0.3), **arms(-1.4, 0.5), "neck_yaw": -0.4, **sway(0.1)}),
        (1.1, {**twist(-0.3), **arms(0.5, -1.4), "neck_yaw": 0.4, **sway(-0.1)}),
        (1.65, {**twist(0.3), **arms(-2.6, -0.3), "neck_yaw": -0.4, **sway(0.1)}),
        (2.2, {**twist(-0.3), **arms(-0.3, -2.6), "neck_yaw": 0.4, **sway(-0.1)}), (2.85, {})]),
    "peekaboo": dict(desc="hide behind the arms, then surprise", loop=True, keys=[
        (0.0, {}), (0.5, arms(-2.0)), (1.5, {**arms(-2.0), "neck_yaw": 0.15}), (1.75, arms(-2.8)), (2.3, arms(-2.8)), (2.8, {})]),
    "march": dict(desc="stomp on the spot", loop=True, keys=[
        (0.0, {}), (0.3, {**sway(0.24), **arms(-0.7, 0.5)}), (0.75, {**sway(-0.24), **arms(0.5, -0.7)}),
        (1.2, {**sway(0.24), **arms(-0.7, 0.5)}), (1.65, {**sway(-0.24), **arms(0.5, -0.7)}), (2.0, {})]),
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
    sk = {"stand": dict(desc="balance and recover from pushes"), "walk": dict(desc="walk and turn on command")}
    sk.update(MOTIONS)
    sk.update(load_custom())
    return sk


def get_motion(name):
    m = {**MOTIONS, **load_custom()}
    if name not in m:
        raise KeyError(f"unknown skill '{name}'. Known: {', '.join(all_skills())}")
    return m[name]
