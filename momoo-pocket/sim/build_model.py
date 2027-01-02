"""
Build the MuJoCo model from robot_description.json (written by cad/pocket_gen.py).
Servo strength, weights and sizes all come from the CAD, so a design change reaches the simulator.

    python build_model.py robot_description.json      -> momoo_pocket.xml (meshes/ next to it)
"""
import json
import sys

M = 0.001
COL = {"white": "0.95 0.95 0.96 1", "pink": "0.93 0.42 0.66 1", "servo": "0.12 0.12 0.13 1"}


def main(path="robot_description.json", out="momoo_pocket.xml"):
    d = json.load(open(path))
    sv = d["servo_info"]
    bodies, joints = d["bodies"], {j["name"]: j for j in d["joints"]}
    children = {}
    for name, b in bodies.items():
        children.setdefault(b["parent"], []).append(name)
    geoms_by_body = {}
    for g in d["geoms"]:
        geoms_by_body.setdefault(g["body"], []).append(g)
    pm_by_body = {}
    for p in d["point_masses"]:
        pm_by_body.setdefault(p["body"], []).append(p)
    soles = {s["body"]: s for s in d["soles"]}
    coll = {}
    for c in d.get("collision", []):
        coll.setdefault(c["body"], []).append(c["mesh"])
    meshes = {g["mesh"].split("/")[-1][:-4]: g["mesh"] for g in d["geoms"] + d.get("collision", [])}

    def p3(v):
        return f"{v[0] * M:.5f} {v[1] * M:.5f} {v[2] * M:.5f}"

    def rel(a, b):
        return p3([a[i] - b[i] for i in range(3)])

    X = []
    A = X.append
    A(f'<mujoco model="{d["name"]}">')
    A('  <compiler angle="radian" meshdir="."/>')
    A('  <option timestep="0.002" integrator="implicitfast"/>')
    A('  <default>')
    t = sv["torque_nm"]          # torque falls to zero at the servo's top speed: damping = stall torque / speed
    A(f'    <joint damping="{t / sv["speed"]:.4f}" armature="0.0003" frictionloss="0.006"/>')
    A(f'    <position kp="2.0" kv="0.0" forcerange="-{t} {t}" ctrllimited="true"/>')
    A('    <geom friction="0.9 0.02 0.002" solref="0.004 1"/>')
    A('  </default>')
    A('  <asset>')
    for n, f in meshes.items():
        A(f'    <mesh name="{n}" file="{f}" scale="{M} {M} {M}"/>')
    A('    <texture name="grid" type="2d" builtin="checker" rgb1=".85 .85 .85" rgb2=".75 .75 .75" width="512" height="512"/>')
    A('    <material name="grid" texture="grid" texrepeat="10 10"/>')
    A('  </asset>')
    A('  <worldbody>')
    A('    <light pos="0 -1 2" dir="0 0.5 -1" diffuse="0.8 0.8 0.8"/>')
    A('    <geom name="floor" type="plane" size="3 3 0.1" material="grid" contype="1" conaffinity="1"/>')

    def emit(name, parent_origin, indent):
        b = bodies[name]
        o = b["origin"]
        pad = "  " * indent
        A(f'{pad}<body name="{name}" pos="{rel(o, parent_origin)}">')
        if b["joint"] is None:
            A(f'{pad}  <freejoint name="root"/>')
            A(f'{pad}  <site name="imu" pos="{rel(d["imu"], o)}"/>')
        else:
            j = joints[b["joint"]]
            A(f'{pad}  <joint name="{j["name"]}" axis="{j["axis"][0]} {j["axis"][1]} {j["axis"][2]}" range="{j["range"][0]} {j["range"][1]}"/>')
        for g in geoms_by_body.get(name, []):
            mesh = g["mesh"].split("/")[-1][:-4]
            A(f'{pad}  <geom type="mesh" mesh="{mesh}" pos="{p3([-o[0], -o[1], -o[2]])}" mass="{g["mass_g"] / 1000:.4f}" '
              f'rgba="{COL.get(g["colour"], "0.8 0.8 0.8 1")}" contype="0" conaffinity="0" group="1"/>')
        for mf in coll.get(name, []):                     # solid shapes: they touch the floor, and the legs touch each other
            n = mf.split("/")[-1][:-4]
            bits = ("2", "5") if name[0] == "L" and name[2:] != "arm" else ("4", "3") if name[0] == "R" and name[2:] != "arm" else ("0", "1")
            A(f'{pad}  <geom name="{n}" type="mesh" mesh="{n}" pos="{p3([-o[0], -o[1], -o[2]])}" mass="0" friction="0.4 0.01 0.001" '
              f'rgba="0 0 0 0" contype="{bits[0]}" conaffinity="{bits[1]}" group="3"/>')
        for pmass in pm_by_body.get(name, []):
            A(f'{pad}  <geom name="{pmass["name"]}" type="sphere" size="0.004" pos="{rel(pmass["pos"], o)}" '
              f'mass="{pmass["mass_g"] / 1000:.4f}" rgba="0 0 0 0" contype="0" conaffinity="0"/>')
        if name in soles:
            s = soles[name]
            side = name.split("_")[0]
            A(f'{pad}  <geom name="{side}_sole" type="box" pos="{rel(s["center"], o)}" '
              f'size="{p3([(s["size"][0] - 4.0) / 2, (s["size"][1] - 4.0) / 2, s["size"][2] / 2])}" mass="0.0005" friction="0.8 0.02 0.002" '
              f'contype="0" conaffinity="1" rgba="0.93 0.42 0.66 0"/>')
        for ch in children.get(name, []):
            emit(ch, o, indent + 1)
        A(f'{pad}</body>')

    emit("torso", (0, 0, 0), 2)
    A('  </worldbody>')
    A('  <actuator>')
    for j in d["joints"]:
        A(f'    <position name="{j["name"]}" joint="{j["name"]}" ctrlrange="-3.1 3.1"/>')
    A('  </actuator>')
    A('</mujoco>')
    open(out, "w").write("\n".join(X))
    print(f"wrote {out}: {len(d['joints'])} joints, {len(meshes)} meshes")


if __name__ == "__main__":
    main(*sys.argv[1:])
