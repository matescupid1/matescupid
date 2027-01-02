"""
Momoo Pocket skill library.

  stand / walk    built-in learning tasks
  motion skills   keyframes (poses over time); Momoo learns to do them without falling
  your own        skills/*.json - made by record.py, import_motion.py or the Hub

Joints: neck_yaw, {L,R}_shoulder_pitch, {L,R}_hip_pitch, {L,R}_ankle_roll  (radians)
  neck_yaw + = look left        shoulder_pitch - = arm forward (-1.55 = straight forward)
  hip_pitch - = leg forward      ankle_roll + on both = body leans left, over the left foot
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


def bow(a):
    """Tip the upper body on both hips: + = lean forward, - = lean back."""
    return {"L_hip_pitch": a, "R_hip_pitch": a}


# The motors turn 90 degrees each way, so the arms reach straight forward (-1.55) and straight back (1.55).
MOTIONS = {
    "wave": dict(desc="wave hello", loop=True, keys=[
        (0.0, {}), (0.5, {"R_shoulder_pitch": -1.5, "neck_yaw": -0.25, **bow(-0.12)}), (0.8, {"R_shoulder_pitch": -0.85, "neck_yaw": -0.25, **bow(-0.12)}),
        (1.1, {"R_shoulder_pitch": -1.5, "neck_yaw": -0.1, **bow(-0.12)}), (1.4, {"R_shoulder_pitch": -0.85, "neck_yaw": -0.25, **bow(-0.12)}),
        (1.7, {"R_shoulder_pitch": -1.5, "neck_yaw": -0.25, **bow(-0.12)}), (2.3, {})]),
    "cheer": dict(desc="both arms up, leaning back", loop=True, keys=[
        (0.0, {}), (0.5, {**arms(-1.55), **bow(-0.18)}), (0.8, arms(-0.9)), (1.1, {**arms(-1.55), **bow(-0.18)}), (1.4, arms(-0.9)), (1.9, {})]),
    "bow": dict(desc="a polite bow", loop=True, keys=[
        (0.0, {}), (0.8, {**bow(0.23), **arms(0.7)}), (1.5, {**bow(0.23), **arms(0.7)}), (2.3, {})]),
    "shake_no": dict(desc="shake head no", loop=True, keys=[
        (0.0, {}), (0.25, {"neck_yaw": 0.6}), (0.55, {"neck_yaw": -0.6}), (0.85, {"neck_yaw": 0.6}), (1.15, {"neck_yaw": -0.6}), (1.4, {})]),
    "look_around": dict(desc="curious look around", loop=True, keys=[
        (0.0, {}), (0.8, {"neck_yaw": 1.0}), (1.5, {"neck_yaw": 1.0}), (2.5, {"neck_yaw": -1.0}), (3.2, {"neck_yaw": -1.0}), (4.0, {})]),
    "sway": dict(desc="rock side to side", loop=True, keys=[
        (0.0, {}), (0.5, sway(0.12)), (1.1, sway(-0.12)), (1.7, sway(0.12)), (2.3, sway(-0.12)), (2.8, {})]),
    "happy_dance": dict(desc="bounce, sway and swing the arms", loop=True, keys=[
        (0.0, {}), (0.5, {**sway(0.1), **bow(0.12), **arms(-1.4, 0.5), "neck_yaw": -0.4}),
        (1.0, {**sway(-0.1), **bow(-0.1), **arms(0.5, -1.4), "neck_yaw": 0.4}),
        (1.5, {**sway(0.1), **bow(0.12), **arms(-1.4, -0.3), "neck_yaw": -0.4}),
        (2.0, {**sway(-0.1), **bow(-0.1), **arms(-0.3, -1.4), "neck_yaw": 0.4}), (2.6, {})]),
    "peekaboo": dict(desc="hide behind the arms, then surprise", loop=True, keys=[
        (0.0, {}), (0.6, {**arms(-1.5), **bow(0.15)}), (1.6, {**arms(-1.5), **bow(0.15), "neck_yaw": 0.15}), (1.95, {**arms(0.9), **bow(-0.15)}), (2.5, {**arms(0.9), **bow(-0.15)}), (3.1, {})]),
    "march": dict(desc="stomp on the spot", loop=True, keys=[
        (0.0, {}), (0.3, {**sway(0.14), **arms(-0.7, 0.5), "R_hip_pitch": -0.2}), (0.75, {**sway(-0.14), **arms(0.5, -0.7), "L_hip_pitch": -0.2}),
        (1.2, {**sway(0.14), **arms(-0.7, 0.5), "R_hip_pitch": -0.2}), (1.65, {**sway(-0.14), **arms(0.5, -0.7), "L_hip_pitch": -0.2}), (2.0, {})]),
}

# Getting up after a fall (movements found by search in the simulator, then practised like every other skill).
GETUPS = {"getup_front": "get up from the face", "getup_back": "get up from the back",
          "roll_left": "roll from the left side onto the front", "roll_right": "roll from the right side onto the front",
          "getup_front2": "get up from the face, second way", "getup_back2": "get up from the back, second way"}
for _n, _k in json.load(open(os.path.join(HERE, "getup.json"))).items():
    MOTIONS[_n] = dict(desc=GETUPS[_n], loop=False, keys=[(t, p) for t, p in _k])
for _n in ("getup_front2", "getup_back2"):       # learned separately: where one way fails, the other often works
    MOTIONS[_n] = dict(MOTIONS[_n[:-1]], desc=GETUPS[_n])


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
