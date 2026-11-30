Momoo simulation + skill-learning kit (MuJoCo)

Start here: double-click START_TRAINING.bat, or read TRAINING.md.

  learn.py      teach skills (python learn.py --list / wave / all)
  play.py       watch skills in the viewer
  record.py     teach a new move by posing it
  skills.py     the skill library (keyframe motions), add your own here or with record.py
  skills/       your recorded moves (JSON)
  evaluate.py   test a skill with random pushes, saves a video
  momoo_env.py  the learning environment (rewards, sensors, pushes, fast mode)
  momoo.xml, meshes/   robot model built from the real printed parts + 18 STS3215 servos
  tests.py      engineering tests (torques, collisions)
  momoo_leg.py, momoo_body.py, gen_mjcf2.py   parametric CAD + model generator (needs cadquery)
