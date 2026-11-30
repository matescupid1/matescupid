"""
Build the MuJoCo model of the complete Momoo from the real CAD parts
(legs from momoo_leg.py, torso/arms/neck/head from momoo_body.py).

Usage: python gen_mjcf2.py STS3215_03a.step sim_dir
"""
import os
import sys
import runpy
import contextlib
import io
import cadquery as cq

STEP, OUT = sys.argv[1], sys.argv[2]
HERE = os.path.dirname(os.path.abspath(__file__))
os.makedirs(f"{OUT}/meshes", exist_ok=True)
sys.argv = ["momoo_body.py", STEP, OUT]
with contextlib.redirect_stdout(io.StringIO()):
    B = runpy.run_path(os.path.join(HERE, "momoo_body.py"), run_name="lib")
Lg = B["L"]

PLA = 1.24 * 0.75          # g/cm3 effective (walls + 40% infill)
SERVO_G = 60.0
TORQUE = 2.94              # N*m (STS3215 12 V, 30 kg*cm)
M = 0.001
PINK, BLACK, FACE = "0.9 0.5 0.82 1", "0.12 0.12 0.13 1", "0.95 0.85 0.92 1"

mesh_files = {}


def export(shape, name):
    cq.exporters.export(cq.Workplane().add(shape), f"{OUT}/meshes/{name}.stl", tolerance=0.1, angularTolerance=0.3)
    mesh_files[name] = f"meshes/{name}.stl"


def grams(part):
    return part.val().Volume() / 1000 * PLA


parts, servos = B["parts"], B["servos"]
for k, v in parts.items():
    if not (k.startswith(("R_", "L_")) and k.split("_", 1)[1] in ("hip_yaw_link", "hip_cross", "thigh", "shin", "foot")):
        export(v.val(), k)
for k, v in servos.items():
    if not k.endswith(("_yaw", "_roll", "_pitch", "_knee", "_ankle")) or k.startswith("neck") or "shoulder" in k or "hip_yaw" in k:
        export(v, f"servo_{k}")
leg_mass = {}
for side, s in (("R", -1), ("L", 1)):
    lsv, lp = Lg["build_leg"](s)
    for k, v in lsv.items():
        if k != "yaw":
            export(v, f"servo_{side}_{k}")
    for k, v in lp.items():
        export(v.val(), f"{side}_{k}")
        leg_mass[f"{side}_{k}"] = grams(v)


def p(x, y, z):
    return f"{x * M:.5f} {y * M:.5f} {z * M:.5f}"


def mg(name, mass, rgba, origin, collide=True):
    ox, oy, oz = origin
    c = 1 if collide else 0
    return (f'<geom type="mesh" mesh="{name}" pos="{p(-ox, -oy, -oz)}" mass="{mass / 1000:.4f}" rgba="{rgba}" '
            f'contype="{c}" conaffinity="{c}"/>')


def ball(name, mass, pos, origin):
    """invisible point mass for electronics"""
    return (f'<geom name="{name}" type="sphere" size="0.008" pos="{p(pos[0] - origin[0], pos[1] - origin[1], pos[2] - origin[2])}" '
            f'mass="{mass / 1000:.4f}" rgba="0.2 0.6 0.3 0" contype="0" conaffinity="0"/>')


J = dict(ankle=Lg["ankle_z"], knee=Lg["knee_z"], pitch=Lg["hip_pitch_z"], roll=Lg["hip_roll_z"], yaw=Lg["hip_yaw_z"])
spacing = Lg["leg_spacing"]
T0 = (0.0, 0.0, J["yaw"])
X = []
A = X.append
A('<mujoco model="momoo">')
A('  <compiler angle="radian" meshdir="."/>')
A('  <option timestep="0.002" integrator="implicitfast"/>')
A('  <default>')
A('    <joint damping="0.08" armature="0.005" frictionloss="0.03"/>')
A(f'    <position kp="12" kv="0.25" forcerange="-{TORQUE} {TORQUE}" ctrllimited="true"/>')
A('    <geom friction="0.9 0.02 0.002" solref="0.004 1"/>')
A('  </default>')
A('  <asset>')
for n, f in mesh_files.items():
    A(f'    <mesh name="{n}" file="{f}" scale="{M} {M} {M}"/>')
A('    <texture name="grid" type="2d" builtin="checker" rgb1=".85 .85 .85" rgb2=".75 .75 .75" width="512" height="512"/>')
A('    <material name="grid" texture="grid" texrepeat="8 8"/>')
A('  </asset>')
A('  <worldbody>')
A('    <light pos="0 -1 2" dir="0 0.5 -1" diffuse="0.8 0.8 0.8"/>')
A('    <geom name="floor" type="plane" size="5 5 0.1" material="grid"/>')
A(f'    <body name="torso" pos="{p(*T0)}">')
A('      <freejoint name="root"/>')
A('      <site name="imu" pos="0 0 -0.02"/>')
A("      " + mg("torso_lower", grams(parts["torso_lower"]), PINK, T0))
A("      " + mg("torso_upper", grams(parts["torso_upper"]), PINK, T0))
for k in ("R_hip_yaw", "L_hip_yaw", "R_shoulder_pitch", "L_shoulder_pitch", "neck_yaw"):
    A("      " + mg(f"servo_{k}", SERVO_G, BLACK, T0, collide=False))
A("      " + ball("battery_3S", 185, (31, 0, 253), T0))
A("      " + ball("pi5", 70, (-38, 0, 320), T0))
A("      " + ball("boards", 40, (-10, 0, 250), T0))
A("      " + ball("speaker", 15, (44, 0, 306), T0))

# neck + head
Pny = (0, 0, B["neck_z"])
Pnp = (0, 0, B["neck_pitch_z"])
rel = lambda a, b: p(a[0] - b[0], a[1] - b[1], a[2] - b[2])
A(f'      <body name="neck" pos="{rel(Pny, T0)}">')
A('        <joint name="neck_yaw" axis="0 0 1" range="-1.6 1.6"/>')
A("        " + mg("neck_link", grams(parts["neck_link"]), PINK, Pny))
A(f'        <body name="head" pos="{rel(Pnp, Pny)}">')
A('          <joint name="neck_pitch" axis="0 1 0" range="-0.45 0.45"/>')
for k, col in (("head_floor", PINK), ("head_shell", PINK), ("head_face", FACE)):
    A("          " + mg(k, grams(parts[k]), col, Pnp))
A("          " + mg("servo_neck_pitch", SERVO_G, BLACK, Pnp, collide=False))
A("          " + ball("screen_cam_mic", 30, (45, 0, B["screen_z"]), Pnp))
A(f'          <geom type="box" pos="{p(B["hx1"] - B["face_t"] - 1.5 - Pnp[0], 0, B["screen_z"] - Pnp[2])}" '
  f'size="{p(1, B["screen_view"][0] / 2, B["screen_view"][1] / 2)}" mass="0.0001" rgba="0.05 0.05 0.08 1" contype="0" conaffinity="0"/>')
A('        </body>')
A('      </body>')

# arms
for side, s in (("R", -1), ("L", 1)):
    Psp = (0, s * B["shoulder_yc"], B["shoulder_z"])
    Psr = (0, s * B["arm_y"], B["shoulder_z"])
    Pel = (0, s * B["arm_y"], B["elbow_z"])
    A(f'      <body name="{side}_shoulder" pos="{rel(Psp, T0)}">')
    A(f'        <joint name="{side}_shoulder_pitch" axis="0 1 0" range="-3.1 3.1"/>')
    A("        " + mg(f"{side}_shoulder_link", grams(parts[f"{side}_shoulder_link"]), PINK, Psp))
    A("        " + mg(f"servo_{side}_shoulder_roll", SERVO_G, BLACK, Psp, collide=False))
    A(f'        <body name="{side}_upper_arm" pos="{rel(Psr, Psp)}">')
    rng = "0.0 2.0" if s > 0 else "-2.0 0.0"
    A(f'          <joint name="{side}_shoulder_roll" axis="1 0 0" range="{rng}"/>')
    A("          " + mg(f"{side}_upper_arm", grams(parts[f"{side}_upper_arm"]), PINK, Psr))
    A("          " + mg(f"servo_{side}_elbow", SERVO_G, BLACK, Psr, collide=False))
    A(f'          <body name="{side}_forearm" pos="{rel(Pel, Psr)}">')
    A(f'            <joint name="{side}_elbow" axis="0 1 0" range="-2.3 0.1"/>')
    A("            " + mg(f"{side}_forearm", grams(parts[f"{side}_forearm"]), PINK, Pel))
    A('          </body>')
    A('        </body>')
    A('      </body>')

# legs
for side, s in (("R", -1), ("L", 1)):
    y = s * spacing / 2
    Py, Pr, Pp, Pk, Pa = [(0, y, J[k]) for k in ("yaw", "roll", "pitch", "knee", "ankle")]
    A(f'      <body name="{side}_hip_yaw" pos="{rel(Py, T0)}">')
    A(f'        <joint name="{side}_hip_yaw" axis="0 0 1" range="-0.8 0.8"/>')
    A("        " + mg(f"{side}_hip_yaw_link", leg_mass[f"{side}_hip_yaw_link"], PINK, Py))
    A("        " + mg(f"servo_{side}_roll", SERVO_G, BLACK, Py, collide=False))
    A(f'        <body name="{side}_hip_roll" pos="{rel(Pr, Py)}">')
    A(f'          <joint name="{side}_hip_roll" axis="1 0 0" range="-0.33 0.33"/>')
    A("          " + mg(f"{side}_hip_cross", leg_mass[f"{side}_hip_cross"], PINK, Pr))
    A(f'          <body name="{side}_thigh" pos="{rel(Pp, Pr)}">')
    A(f'            <joint name="{side}_hip_pitch" axis="0 1 0" range="-1.8 1.2"/>')
    A("            " + mg(f"{side}_thigh", leg_mass[f"{side}_thigh"], PINK, Pp))
    A("            " + mg(f"servo_{side}_pitch", SERVO_G, BLACK, Pp, collide=False))
    A(f'            <body name="{side}_shin" pos="{rel(Pk, Pp)}">')
    A(f'              <joint name="{side}_knee" axis="0 1 0" range="-0.05 2.3"/>')
    A("              " + mg(f"{side}_shin", leg_mass[f"{side}_shin"], PINK, Pk))
    A("              " + mg(f"servo_{side}_knee", SERVO_G, BLACK, Pk, collide=False))
    A("              " + mg(f"servo_{side}_ankle", SERVO_G, BLACK, Pk, collide=False))
    A(f'              <body name="{side}_foot" pos="{rel(Pa, Pk)}">')
    A(f'                <joint name="{side}_ankle" axis="0 1 0" range="-1.1 1.1"/>')
    A("                " + mg(f"{side}_foot", leg_mass[f"{side}_foot"] + 15, PINK, Pa, collide=False))
    A(f'                <geom name="{side}_sole" type="box" pos="{p(12, s * 4, 1.5 - J["ankle"])}" size="{p(55, 33, 1.5)}" '
      f'mass="0.001" friction="1.1 0.02 0.002" rgba="0.3 0.3 0.3 1"/>')
    A('              </body>')
    A('            </body>')
    A('          </body>')
    A('        </body>')
    A('      </body>')
A('    </body>')
A('  </worldbody>')
acts = ["neck_yaw", "neck_pitch"]
for side in ("R", "L"):
    acts += [f"{side}_shoulder_pitch", f"{side}_shoulder_roll", f"{side}_elbow"]
for side in ("R", "L"):
    acts += [f"{side}_hip_yaw", f"{side}_hip_roll", f"{side}_hip_pitch", f"{side}_knee", f"{side}_ankle"]
A('  <actuator>')
for a in acts:
    A(f'    <position name="{a}" joint="{a}" ctrlrange="-3.1 3.1"/>')
A('  </actuator>')
A('  <sensor>')
A('    <framequat name="imu_quat" objtype="site" objname="imu"/>')
A('    <gyro name="imu_gyro" site="imu"/>')
A('    <accelerometer name="imu_acc" site="imu"/>')
A('  </sensor>')
A('</mujoco>')
open(f"{OUT}/momoo.xml", "w").write("\n".join(X))
print(f"wrote {OUT}/momoo.xml with {len(mesh_files)} meshes")
