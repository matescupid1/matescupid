"""
Build the MuJoCo model of Momoo Mini from the CAD (mini_cad.py).

Usage: python gen_mjcf_mini.py out_dir
Writes out_dir/momoo_mini.xml + out_dir/meshes/*.stl
"""
import contextlib
import io
import os
import runpy
import sys

import cadquery as cq

OUT = sys.argv[1] if len(sys.argv) > 1 else "sim_mini"
HERE = os.path.dirname(os.path.abspath(__file__))
os.makedirs(f"{OUT}/meshes", exist_ok=True)
sys.argv = ["mini_cad.py", os.path.join(OUT, "_cad")]
with contextlib.redirect_stdout(io.StringIO()):
    C = runpy.run_path(os.path.join(HERE, "mini_cad.py"), run_name="lib")

PLA = 1.24 * 0.85          # g/cm3 effective (small parts are mostly walls)
SERVO_G = 13.2             # SCS0009
TORQUE = 0.22              # N*m  (2.3 kg*cm stall at 6 V)
M = 0.001
PINK, WHITE, BLACK = "0.9 0.5 0.82 1", "0.95 0.9 0.93 1", "0.12 0.12 0.13 1"
parts, servos, S = C["parts"], C["servos"], C["S"]
meshes = {}


def export(shape, name):
    cq.exporters.export(cq.Workplane().add(shape), f"{OUT}/meshes/{name}.stl", tolerance=0.05, angularTolerance=0.3)
    meshes[name] = f"meshes/{name}.stl"


for k, v in parts.items():
    export(v.val(), k)
for k, v in servos.items():
    export(v.val(), f"servo_{k}")
g = lambda k: parts[k].val().Volume() / 1000 * PLA


def origin(k):
    t = S[k].toTuple()[0]
    return (t[0], t[1], t[2])


def p(x, y, z):
    return f"{x * M:.5f} {y * M:.5f} {z * M:.5f}"


def rel(a, b):
    return p(a[0] - b[0], a[1] - b[1], a[2] - b[2])


def mg(name, mass, rgba, o, collide=True):
    c = 1 if collide else 0
    return (f'<geom type="mesh" mesh="{name}" pos="{p(-o[0], -o[1], -o[2])}" mass="{mass / 1000:.4f}" '
            f'rgba="{rgba}" contype="{c}" conaffinity="{c}"/>')


def pm(name, grams, pos, o):
    return (f'<geom name="{name}" type="sphere" size="0.004" pos="{rel(pos, o)}" mass="{grams / 1000:.4f}" '
            f'rgba="0 0 0 0" contype="0" conaffinity="0"/>')


T0 = (C["thigh_dx"], 0.0, C["roll_z"])
X = []
A = X.append
A('<mujoco model="momoo_mini">')
A('  <compiler angle="radian" meshdir="."/>')
A('  <option timestep="0.002" integrator="implicitfast"/>')
A('  <default>')
A('    <joint damping="0.01" armature="0.0003" frictionloss="0.004"/>')
A(f'    <position kp="2.5" kv="0.04" forcerange="-{TORQUE} {TORQUE}" ctrllimited="true"/>')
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
A('    <geom name="floor" type="plane" size="3 3 0.1" material="grid"/>')
A(f'    <body name="torso" pos="{p(*T0)}">')
A('      <freejoint name="root"/>')
A(f'      <site name="imu" pos="{rel((C["thigh_dx"], 0, C["body_z0"] + 8), T0)}"/>')
A("      " + mg("body", g("body"), PINK, T0))
A("      " + mg("body_lid", g("body_lid"), PINK, T0))
for k in ("R_hip_roll", "L_hip_roll", "neck_yaw"):
    A("      " + mg(f"servo_{k}", SERVO_G, BLACK, T0, collide=False))
bz = C["body_z0"]
A("      " + pm("battery_2S_450", 28, (-6, 0, bz + 14), T0))
A("      " + pm("pi_zero_2w", 11, (-27, 0, bz + 32), T0))
A("      " + pm("boards_ubec_amp", 22, (5, 0, bz + 30), T0))
A("      " + pm("speaker", 6, (C["bx1"] - 5, 0, bz + 22), T0))
Oy, Op = origin("neck_yaw"), origin("neck_pitch")
A(f'      <body name="neck" pos="{rel(Oy, T0)}">')
A('        <joint name="neck_yaw" axis="0 0 1" range="-1.4 1.4"/>')
A("        " + mg("neck", g("neck"), PINK, Oy))
A(f'        <body name="head" pos="{rel(Op, Oy)}">')
A('          <joint name="neck_pitch" axis="0 1 0" range="-0.5 0.5"/>')
A("          " + mg("head", g("head"), WHITE, Op))
A("          " + mg("head_cap", g("head_cap"), WHITE, Op))
A("          " + mg("servo_neck_pitch", SERVO_G, BLACK, Op, collide=False))
A("          " + pm("screen_mic", 10, (C["hx1"] - 4, 0, C["hz0"] + C["head"] / 2), Op))
A(f'          <geom type="cylinder" size="{C["screen_d"] / 2 * M:.4f} 0.0005" pos="{rel((C["hx1"] - 3.0, 0, C["hz0"] + C["head"] / 2 + 2), Op)}" '
  f'quat="0.7071 0 0.7071 0" rgba="0.05 0.05 0.08 1" contype="0" conaffinity="0" mass="0.0001"/>')
A('        </body>')
A('      </body>')
for side, s in (("R", -1), ("L", 1)):
    Or, Ot, Ok, Oa = (origin(f"{side}_{k}") for k in ("hip_roll", "hip_pitch", "knee", "ankle"))
    A(f'      <body name="{side}_hip" pos="{rel(Or, T0)}">')
    A(f'        <joint name="{side}_hip_roll" axis="1 0 0" range="-0.35 0.35"/>')
    A("        " + mg(f"{side}_hip_cross", g(f"{side}_hip_cross"), PINK, Or))
    A(f'        <body name="{side}_thigh" pos="{rel(Ot, Or)}">')
    A(f'          <joint name="{side}_hip_pitch" axis="0 1 0" range="-1.4 1.0"/>')
    A("          " + mg(f"{side}_thigh", g(f"{side}_thigh"), PINK, Ot))
    A("          " + mg(f"servo_{side}_hip_pitch", SERVO_G, BLACK, Ot, collide=False))
    A(f'          <body name="{side}_shin" pos="{rel(Ok, Ot)}">')
    A(f'            <joint name="{side}_knee" axis="0 1 0" range="-1.2 1.2"/>')
    A("            " + mg(f"{side}_shin", g(f"{side}_shin"), PINK, Ok))
    A("            " + mg(f"servo_{side}_knee", SERVO_G, BLACK, Ok, collide=False))
    A("            " + mg(f"servo_{side}_ankle", SERVO_G, BLACK, Ok, collide=False))
    A(f'            <body name="{side}_foot" pos="{rel(Oa, Ok)}">')
    A(f'              <joint name="{side}_ankle" axis="0 1 0" range="-1.0 1.0"/>')
    A("              " + mg(f"{side}_foot", g(f"{side}_foot") + 4, PINK, Oa, collide=False))
    fx, fy = 6.0, s * (C["leg_spacing"] / 2 + 3)
    A(f'              <geom name="{side}_sole" type="box" pos="{rel((fx, fy, C["pad_t"] / 2), Oa)}" '
      f'size="{p(C["foot_len"] / 2, C["foot_w"] / 2, C["pad_t"] / 2)}" mass="0.001" friction="1.0 0.02 0.002" rgba="0.3 0.3 0.3 1"/>')
    A('            </body>')
    A('          </body>')
    A('        </body>')
    A('      </body>')
A('    </body>')
A('  </worldbody>')
acts = ["neck_yaw", "neck_pitch"] + [f"{s}_{j}" for s in "RL" for j in ("hip_roll", "hip_pitch", "knee", "ankle")]
A('  <actuator>')
for a in acts:
    A(f'    <position name="{a}" joint="{a}" ctrlrange="-3 3"/>')
A('  </actuator>')
A('</mujoco>')
open(f"{OUT}/momoo_mini.xml", "w").write("\n".join(X))
print(f"wrote {OUT}/momoo_mini.xml ({len(meshes)} meshes, {len(acts)} servos)")
