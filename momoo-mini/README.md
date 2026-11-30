# Momoo Mini

A ~26 cm, 3D-printed walking and talking desk robot that learns like a toddler: white with
pink accents, 16 Feetech SCS0009 micro servos (5 per leg incl. sideways ankles, 2 per arm, 2 neck),
a Raspberry Pi Zero 2 W, a round screen face, and a "Hub" program on your laptop that hears,
speaks, remembers, develops a personality and trains new moves in a physics simulator.

![Momoo Mini v2](renders/momoo_mini_v2.png)

## Procedural design

The whole robot is generated from the spec at the top of `cad/momoo_gen.py` (servo type, which
joints exist, stance, feet, arms, head, colours). One command rebuilds everything consistently:

```
python make_robot.py                 # default spec
python make_robot.py my_spec.json    # e.g. {"legs": {"hip_yaw": true, "spacing": 62}}
```

It fit-checks every part against every servo, lays the parts flat in `print/`, builds the
simulator model `sim/momoo_mini.xml`, and writes `robot_description.json` for the robot (servo
IDs, directions, limits) and the Hub (limits for moves the brain invents). Retrain after changes.

## Momoo Studio (the easy way)

Double-click **`START_STUDIO.bat`**. A window opens in your browser with everything in one place:
drop in a Mixamo `.fbx` (or `.bvh`), see the animation on Momoo, press **Train**, watch it learn
live, test it with pushes, and it's exported for the robot automatically when training finishes.
Importing Mixamo FBX files needs [Blender](https://www.blender.org) installed (free).

## Skills from animations (Mixamo, mocap)

Any animation clip can become a skill: Momoo copies the motion onto its own joints and then
learns in the simulator to do it without falling (and, for runs and walk styles, to travel
at the clip's speed).

```
cd sim
python import_motion.py clips/cmu_09_01_run.bvh run     # BVH (CMU mocap, Mixamo via Blender...)
python import_motion.py my_mixamo_dance.fbx dance        # FBX needs Blender installed
python learn.py run                                      # moving skills start from the walk brain
python watch.py run                                      # watch it learn live
```

`--scale` (default 0.5) sets how much of the human leg swing to copy. The tempo is adapted to
Momoo's size and servo speed. The included run comes from the free CMU motion-capture library
(subject 9, clip 1). Real running (both feet in the air) is beyond SCS0009 servos; Momoo learns
a fast jog in that style at ~0.2 m/s, about twice its walking speed.

## How it fits together

```
 Robot (Pi Zero 2 W)                         Hub (your laptop, same Wi-Fi)
 ─────────────────────                       ──────────────────────────────
 50 Hz balance + motion  ◄── skills (ONNX) ── simulator training (MuJoCo + PPO)
 microphone ── speech ──────────────────────► hearing (faster-whisper, any language)
 round screen face ◄── emotion ─┐             toddler brain (Claude): memory, personality,
 speaker ◄─────────── voice ────┴──────────── voice choice, actions, new moves to learn
 IMU (balance sensor)                         voice (edge-tts) · phone dashboard :8765
```

## Folders

| Folder | What |
|---|---|
| `print/` | 24 STL files laid flat for printing (Bambu Lab A1): white parts + pink accent parts |
| `cad/` | Procedural generator `momoo_gen.py` (CadQuery) |
| `studio/` | Momoo Studio app (`START_STUDIO.bat`) |
| `sim/` | MuJoCo model + skill learning (`learn.py`, `play.py`, `record.py`, `export_onnx.py`) |
| `hub/` | Laptop program: hearing, voice, toddler brain, trainer, dashboard |
| `robot/` | Raspberry Pi program: servos, IMU, face, audio, skill runner, calibration |
| `renders/` | Pictures and a 3D model of the assembly |

## Quick start

1. **Print** everything in `print/` (see the print table in the guide).
2. **Train** on the laptop: double-click `START_TRAINING.bat` (stand, walk, motions, getup).
3. **Hub**: double-click `START_HUB.bat` (asks for a Claude API key once).
4. **Robot**: flash Raspberry Pi OS Lite 64-bit, copy `robot/` to the Pi, run `bash setup_pi.sh`,
   set `HUB_URL` in `config.py`, then `calibrate.py` (IDs, zero pose, test).
5. Switch on. Momoo Mini wakes up, says hello, and starts learning.

The full step-by-step guide, parts list and wiring are in the project guide page.

## Status

| Part | State |
|---|---|
| CAD | All 24 parts fit-checked against all 16 servos (no overlaps) |
| Simulation | Model generated from the design; more push-resistant than v1; stand learned |
| Hub | Tested offline (brain request/JSON, memory, move queue, dashboard) |
| Robot code | Written to the parts' datasheets; **not yet tested on real hardware** |
