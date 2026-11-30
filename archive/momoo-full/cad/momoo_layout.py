"""
Momoo walking companion - Phase 1 layout.

Places real STS3215 servos (from the SO-ARM100 STEP model), the electronics,
and Momoo-style cosmetic shells, then exports a coloured glTF for review and
prints a mass / centre-of-mass estimate.

Frame: X forward, Y left, Z up, mm. Sole of the feet at Z = 0.
"""
import sys
import cadquery as cq
from cadquery.occ_impl.exporters.assembly import exportGLTF

STEP = sys.argv[1] if len(sys.argv) > 1 else "STS3215_03a.step"
OUT = sys.argv[2] if len(sys.argv) > 2 else "momoo_layout.glb"

# ============================================================
# PARAMETERS
# ============================================================
leg_spacing = 90.0      # mm between left/right leg centre lines
ankle_z = 30.0          # ankle pitch axis height
knee_z = 122.0          # knee pitch axis
hip_pitch_z = 184.0     # hip pitch axis
hip_roll_z = 214.0      # hip roll axis (servo lies across the pelvis)
hip_yaw_z = 249.0       # hip yaw servo centre (shaft points down)

torso_w, torso_d = 140.0, 92.0
torso_z0, torso_z1 = 200.0, 330.0
torso_cx = -12.0        # torso centre X (servo bodies extend backwards)

head_size = 100.0
head_z0 = 345.0
shoulder_z = 312.0

# ============================================================
# SERVO MODELS
# ============================================================
_sts = cq.importers.importStep(STEP).val().translate(cq.Vector(-12.5, 0, 0))
# now: output shaft on +Z through the origin, body extends towards -X


def sts3215(origin, shaft, body):
    """Place an STS3215 with its output shaft along `shaft`, body towards `body`."""
    pl = cq.Plane(origin=origin, xDir=tuple(-b for b in body), normal=shaft)
    return _sts.moved(cq.Location(pl))


def scs0009(origin, shaft, body):
    """Micro bus servo 23.2 x 12.1 x 25.25 mm as a simple block + horn."""
    blk = (cq.Workplane("XY").box(23.2, 12.1, 21.0).translate((-5.8, 0, 0))
           .union(cq.Workplane("XY").circle(5.5).extrude(4.25).translate((0, 0, 10.5))))
    pl = cq.Plane(origin=origin, xDir=tuple(-b for b in body), normal=shaft)
    return blk.val().moved(cq.Location(pl))


def rbox(cx, cy, cz, sx, sy, sz, r):
    return (cq.Workplane("XY").box(sx, sy, sz).edges().fillet(r)
            .translate((cx, cy, cz)).val())


def block(cx, cy, cz, sx, sy, sz):
    return cq.Workplane("XY").box(sx, sy, sz).translate((cx, cy, cz)).val()


parts = []      # (name, shape, colour, mass_g)
SERVO = cq.Color(0.12, 0.12, 0.13)
ELEC = cq.Color(0.1, 0.45, 0.2)
SHELL = cq.Color(0.86, 0.45, 0.82)

for side, s in (("R", -1), ("L", 1)):
    y = s * leg_spacing / 2
    parts += [
        (f"{side}_hip_yaw", sts3215((0, y, hip_yaw_z), (0, 0, -1), (-1, 0, 0)), SERVO, 55),
        (f"{side}_hip_roll", sts3215((0, y, hip_roll_z), (1, 0, 0), (0, -s, 0)), SERVO, 55),
        (f"{side}_hip_pitch", sts3215((0, y, hip_pitch_z), (0, s, 0), (0, 0, -1)), SERVO, 55),
        (f"{side}_knee", sts3215((0, y, knee_z), (0, s, 0), (0, 0, -1)), SERVO, 55),
        (f"{side}_ankle", sts3215((0, y, ankle_z), (0, s, 0), (0, 0, 1)), SERVO, 55),
        # cosmetic Momoo shells (thigh, shin, foot)
        (f"{side}_thigh_shell", rbox(0, y, 160, 52, 50, 66, 8), SHELL, 25),
        (f"{side}_shin_shell", rbox(0, y, 84, 52, 50, 96, 8), SHELL, 30),
        (f"{side}_foot", rbox(14, y, 7, 104, 60, 14, 5), SHELL, 45),
        # shoulder + elbow micro servos and arm shells
        (f"{side}_shoulder", scs0009((torso_cx + 10, s * (torso_w / 2 - 8), shoulder_z), (0, s, 0), (0, 0, -1)), SERVO, 13),
        (f"{side}_upper_arm_shell", rbox(torso_cx + 10, s * (torso_w / 2 + 16), shoulder_z - 30, 30, 26, 70, 7), SHELL, 15),
        (f"{side}_elbow", scs0009((torso_cx + 10, s * (torso_w / 2 + 16), shoulder_z - 62), (0, s, 0), (0, 0, -1)), SERVO, 13),
        (f"{side}_forearm_shell", rbox(torso_cx + 10, s * (torso_w / 2 + 16), shoulder_z - 92, 28, 24, 58, 7), SHELL, 12),
    ]

# Neck: yaw in torso top (shaft up), pitch inside the head bottom
parts += [
    ("neck_yaw", sts3215((torso_cx + 5, 0, torso_z1 - 22), (0, 0, 1), (-1, 0, 0)), SERVO, 55),
    ("neck_pitch", sts3215((torso_cx + 5, 0, head_z0 + 22), (0, 1, 0), (0, 0, 1)), SERVO, 55),
]

# Electronics
parts += [
    ("pi5_with_cooler", block(torso_cx - 32, 0, 300, 25, 85, 56), ELEC, 70),
    ("battery_2S_18650", block(22, 0, 246, 19, 72, 38), cq.Color(0.15, 0.3, 0.7), 110),
    ("servo_bus_board", block(torso_cx - 40, 0, 248, 6, 42, 32), ELEC, 15),
    ("buck_5V_5A", block(torso_cx + 30, 40, 300, 12, 30, 40), ELEC, 15),
    ("imu_bno085", block(torso_cx, 0, 225, 18, 26, 4), ELEC, 3),
    ("speaker_28mm", cq.Workplane("YZ").circle(14).extrude(6).translate((torso_cx + torso_d / 2 - 9, 0, 290)).val(), ELEC, 10),
    ("face_display_2in", block(head_size / 2 + torso_cx - 3, 0, head_z0 + 50, 4, 59, 38), cq.Color(0.05, 0.05, 0.08), 20),
    ("camera_module3", block(head_size / 2 + torso_cx - 4, 0, head_z0 + 82, 6, 25, 24), ELEC, 4),
    ("mic_inmp441", block(torso_cx, 0, head_z0 + head_size - 8, 14, 14, 3), ELEC, 2),
]

# Shells: torso and head (Momoo cube head)
parts += [
    ("torso_shell", rbox(torso_cx, 0, (torso_z0 + torso_z1) / 2, torso_d, torso_w, torso_z1 - torso_z0, 14), SHELL, 160),
    ("head_shell", rbox(torso_cx, 0, head_z0 + head_size / 2, head_size, head_size, head_size, 12), SHELL, 110),
]
structural_g = 220  # printed brackets, horns, screws (estimate)

# ============================================================
# MASS / BALANCE ESTIMATE
# ============================================================
total = structural_g
mz = structural_g * 170.0
mx = structural_g * 0.0
for name, shp, col, g in parts:
    c = shp.Center()
    total += g; mz += g * c.z; mx += g * c.x
print(f"Total mass ~{total:.0f} g, centre of mass height ~{mz / total:.0f} mm, x ~{mx / total:.0f} mm")
bb = cq.Compound.makeCompound([p[1] for p in parts]).BoundingBox()
print(f"Overall size: {bb.xlen:.0f} deep x {bb.ylen:.0f} wide x {bb.zlen:.0f} tall mm")

assy = cq.Assembly(name="momoo")
for name, shp, col, g in parts:
    assy.add(shp, name=name, color=col)
exportGLTF(assy, OUT, binary=True)
print("wrote", OUT)
