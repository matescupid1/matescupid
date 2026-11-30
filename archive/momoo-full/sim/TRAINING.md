# Teaching Momoo skills (Windows)

## Fastest start
Double-click **START_TRAINING.bat**. It installs everything, shows the skills Momoo
already knows, opens the learning-curve dashboard, then learns every skill not learned
yet, one after another. Leave the window open; double-click again later to continue.

## Commands (PowerShell in this folder)

| What | Command |
|---|---|
| List skills and which are learned | `python learn.py --list` |
| Learn one skill | `python learn.py dance` |
| Learn several | `python learn.py bow nod_yes cheer` |
| Learn everything | `python learn.py all` |
| Train longer for better results | `python learn.py walk --steps 50000000` |
| Start a skill over | `python learn.py wave --retrain` |
| Watch a skill | `python play.py dance` |
| A little show | `python play.py wave nod_yes dance cheer` |
| Walk with the arrow keys | `python play.py walk` |
| Preview a motion before learning it | `python play.py bow --reference` |
| Teach a NEW move by posing it | `python record.py high_five` then `python learn.py high_five` |
| Test a skill with random pushes | `python evaluate.py dance` |

Progress saves automatically every couple of minutes. Ctrl+C stops; running the same
command again continues where it stopped.

## How long it takes (8-core laptop, rough)
| Skill | Time |
|---|---|
| Motion skills (wave, nod_yes, bow, dance, ...) | 5-15 min each |
| walk | 3-6 h for decent walking, overnight for smooth |
| getup | 3-6 h, may need design tweaks (heavy head) |

## Speed
- Fast mode is on by default: physics at 250 Hz and, for everything except getup, only
  the feet touch the floor. About 2.5-3x faster than before.
- `learn.py` uses 2 simulators per CPU core. More cores = proportionally faster.
- Close other heavy programs, keep the laptop plugged in and stop it from sleeping
  (Settings -> System -> Power -> Never).
- For about 10x faster training, an NVIDIA graphics card (or Google Colab) can run
  thousands of simulators at once; ask Claude for the GPU version.

## Teach by showing (record.py)
Momoo hangs in the air so it can't fall. Drag the sliders in the viewer's **Control**
panel to pose it, press **K** to save a keyframe, **P** to preview, **U** to undo, and
**Enter** to save. Then `python learn.py <name>`: Momoo learns to do your move while
keeping its balance.

## Learning curves
`tensorboard --logdir runs` then open http://localhost:6006 and look at
`rollout/ep_rew_mean`. It should climb.

## Notes
- The model is built from the real printed parts. If the design changes, it is rebuilt
  with gen_mjcf2.py and skills continue from what they learned (much faster than restarting).
- Skills only use sensors the real robot has (balance sensor, servo positions), so they
  can later run on the Raspberry Pi 5 inside Momoo.
