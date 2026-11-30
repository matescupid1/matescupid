"""
One command to (re)build Momoo Mini from its spec:

    python make_robot.py                  default spec (cad/momoo_gen.py)
    python make_robot.py my_spec.json     your changes, e.g. {"legs": {"hip_yaw": true}}

It runs the CAD generator (fit check included), lays the parts flat for printing (print/),
builds the simulator model (sim/), and copies robot_description.json to the robot and Hub,
so the real robot, the simulator and the brain all use the same joints and limits.
Needs the CAD tools:  pip install cadquery trimesh
"""
import glob
import os
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, "cad", "build")


def run(cmd, cwd, env=None):
    print("$", " ".join(cmd))
    subprocess.run(cmd, cwd=cwd, check=True, env=env)


def lay_flat():
    import numpy as np
    import trimesh
    from trimesh.transformations import rotation_matrix as R
    out = os.path.join(HERE, "print")
    for f in glob.glob(os.path.join(out, "*.stl")):
        os.remove(f)
    rots = [np.eye(4), R(np.pi, [1, 0, 0]), R(np.pi / 2, [1, 0, 0]), R(-np.pi / 2, [1, 0, 0]),
            R(np.pi / 2, [0, 1, 0]), R(-np.pi / 2, [0, 1, 0])]
    upright = ("torso", "head", "foot")           # these print best as they stand
    for f in sorted(glob.glob(os.path.join(BUILD, "meshes", "*.stl"))):
        name = os.path.basename(f)[:-4]
        if name.startswith("servo_"):
            continue
        m0 = trimesh.load(f)
        best = None
        for T in ([np.eye(4)] if any(name.endswith(u) for u in upright) else rots):
            m = m0.copy()
            m.apply_transform(T)
            zmin = m.bounds[0][2]
            n, c = m.face_normals, m.triangles_center
            base = m.area_faces[(n[:, 2] < -0.99) & (c[:, 2] < zmin + 0.05)].sum()
            down = m.area_faces[(n[:, 2] < -0.7) & (c[:, 2] > zmin + 0.3)].sum()
            if best is None or base - 0.5 * down > best[0]:
                best = (base - 0.5 * down, m)
        m = best[1]
        m.apply_translation(-m.bounds[0])
        m.apply_translation([-m.extents[0] / 2, -m.extents[1] / 2, 0])
        m.export(os.path.join(out, f"{name}.stl"))
    print(f"print/: {len(glob.glob(os.path.join(out, '*.stl')))} parts laid flat")


def main():
    env = dict(os.environ, MOMOO_BUILD=BUILD)
    run([sys.executable, "momoo_gen.py", *sys.argv[1:]], os.path.join(HERE, "cad"), env)
    lay_flat()
    sim = os.path.join(HERE, "sim")
    shutil.rmtree(os.path.join(sim, "meshes"), ignore_errors=True)
    shutil.copytree(os.path.join(BUILD, "meshes"), os.path.join(sim, "meshes"))
    for dst in (sim, os.path.join(HERE, "robot"), os.path.join(HERE, "hub")):
        shutil.copy(os.path.join(BUILD, "robot_description.json"), dst)
    run([sys.executable, "build_model.py", "robot_description.json", "momoo_mini.xml"], sim)
    print("\nDone. If joints changed, retrain the skills:  cd sim && python learn.py all")


if __name__ == "__main__":
    main()
