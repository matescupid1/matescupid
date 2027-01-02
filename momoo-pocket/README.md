# Momoo Pocket

Momoo on the NOVA parts: an 18 cm, 3D-printed desk robot, white with pink accents, that walks,
turns, dances, waves and gets up again after a fall, with brains it learned in a simulator - and keeps practising in real life.
Seven MG90S servos, one XIAO ESP32S3 Sense, no Raspberry Pi.

![Momoo Pocket](renders/momoo_pocket.png)

> **Status:** all 16 skills are trained and packed into the firmware, and it compiles. In the simulator, with uneven servos:
> dropped 120 times in random positions it stood up again 120 times, 106 of them at the first try. With random pushes it fell
> in 1 of 50 walks (15 s each) and in none of the tricks. It walks at about 3 cm/s and turns in small curves of about 10 degrees a second.
> **Nothing has been printed, wired or run on a real robot yet**, so expect some tuning.

**Building it? Follow [BUILD.md](BUILD.md).** The firmware in `firmware/MomooPocket` already contains
all learned skills, so the robot works without training anything.

## How it learns

1. **In the simulator (your laptop).** `START_STUDIO.bat` opens Momoo Pocket Studio: drop in a Mixamo
   `.fbx` or a `.bvh`, press Train, watch it learn, test it with pushes, press **Send to Momoo**.
   The simulator uses the weights, sizes and joint limits of this exact CAD, and varies servo
   strength, delay, calibration errors and floor grip so that the brain survives the real robot.
2. **In real life (on the robot).** Put it in front of a wall and press *Start practising* on its phone
   page. It walks to the wall and back, measures its speed with the laser, tries small changes
   to its walking rhythm and keeps what works better on your floor.
3. **From you.** Pat its head after a trick and it does that trick more often.
4. **By talking (optional).** `START_HUB.bat` gives it hearing, a voice from the laptop's speaker, a memory and
   a toddler personality. It can invent new moves, and the Hub trains them. Needs a Claude API key
   (pay per use).

## What this body cannot do

- No knees: it takes small steps from the hips. The "run" skill is quick steps in the style of the clip.
- Mixamo clips give it the arms, the leg swing and the rhythm, not the knee bends.
- The servos turn 90 degrees each way, so the arms reach straight forward and straight back, not overhead.
- It has no speaker: it beeps, and the laptop speaks. The camera is not used yet.
- It cannot turn on the spot: every turn is a small curve.
- It cannot see table edges. Let it walk and get up on the floor; the tricks stay in place.

## Folders

| Folder | What |
|---|---|
| `print/` | STL files, two ready plates (`PLATE_white.stl`, `PLATE_pink.stl`), STEP files for editing |
| `cad/pocket_gen.py` | generates every part, checks that nothing collides, writes the simulator description |
| `firmware/MomooPocket/` | the Arduino sketch, with the learned skills inside |
| `firmware/MomooBenchTest/` | tests every part on the table before you build it in |
| `sim/` | simulator, training, `evaluate.py`, animation import |
| `studio/`, `hub/` | the training app and the talking brain |

Changed the CAD? Run `pocket_gen.py` (needs `pip install cadquery trimesh`), then
`sim/build_model.py`, then train again.

```
cd sim
python learn.py --list            # what it knows
python learn.py walk              # train one skill
python evaluate.py walk           # test it with pushes, save a video
python test_getup.py 40           # drop it in random positions and see if it stands up
python export_robot.py all        # pack all skills into the firmware
```

The run clip is from the free CMU motion-capture library (subject 9, clip 1).
