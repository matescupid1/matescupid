"""
Momoo walking robot - Phase 2a: printable leg + hip structure.

Joint system built around the Feetech STS3215 (geometry from the SO-ARM100
STEP model):
  * cradle    - sleeve that holds a servo body by its 4 case screws per face
  * U-bracket - grips BOTH output horn and idler horn (2 x 4 screws), so every
                joint is supported on both sides like a hinge.

Leg chain (5 DoF): hip yaw -> hip roll -> hip pitch -> knee -> ankle.
Printed parts per leg:
  hip_yaw_link  yaw horn plate + roll servo cradle
  hip_cross     roll U-bracket + pitch U-bracket back to back
  thigh         pitch servo cradle + knee U-bracket
  shin          knee servo cradle + ankle servo cradle
  foot          ankle U-bracket + sole plate

Frame: X forward, Y left, Z up, mm, sole at Z = 0.
"""
import math
import sys
import cadquery as cq

STEP = sys.argv[1] if len(sys.argv) > 1 else "STS3215_03a.step"
OUTDIR = sys.argv[2] if len(sys.argv) > 2 else "."

# ============================================================
# PARAMETERS
# ============================================================
wall = 2.5            # cradle wall thickness
arm_t = 3.5           # U-bracket arm thickness
u_reach = 19.0        # U-bracket base distance from the joint axis (clears case corners at 16.1)
u_base_t = 3.5        # U-bracket base thickness
u_width = 26.0        # U-bracket arm width
horn_bolt = 4.9       # horn screw offsets (square pattern +-4.9 mm)
horn_hole_d = 2.7     # clearance for the horn screws supplied with the servo
case_hole_d = 2.2     # clearance for the M2 case screws supplied with the servo
fit = 0.25            # clearance around servo cases
leg_spacing = 100.0   # wider stance for stability
foot_len, foot_w = 110.0, 66.0
sole_t = 5.0          # foot plate thickness
pad_t = 3.0           # TPU anti-slip pad under the foot

# Servo local frame (shaft on +Z through origin, body towards -X):
CASE_X0, CASE_X1 = -35.2, 10.2
CASE_Y = 12.4
CASE_Z = 15.9
FRONT_HORN_Z = 18.7    # outer face of the output horn
REAR_HORN_Z = -17.7    # outer face of the idler horn
CASE_HOLES_TOP = [(-29.0, 10.2), (-29.0, -10.2), (-8.3, 10.2), (-8.3, -10.2)]
CASE_HOLES_BOT = [(-32.8, 10.2), (-32.8, -10.2), (-8.3, 10.2), (-8.3, -10.2)]

# ============================================================
# DERIVED JOINT HEIGHTS (stacked so brackets meet exactly)
# ============================================================
u_span = u_reach + u_base_t                       # axis to outside of U base
cradle_end = -CASE_X0 + fit + wall                # axis to outside of cradle back wall
ankle_z = pad_t + sole_t + u_span
knee_z = ankle_z + 2 * cradle_end                 # shin = two cradles back to back
hip_pitch_z = knee_z + u_span + cradle_end        # thigh = cradle + knee U
hip_roll_z = hip_pitch_z + 2 * u_span             # cross bracket = two U bases
yaw_plate_t = 3.0
roll_case_top = hip_roll_z + CASE_Y + fit + wall
hip_yaw_z = roll_case_top + yaw_plate_t + FRONT_HORN_Z

# ============================================================
# SERVO + PLACEMENT HELPERS
# ============================================================
_sts = cq.importers.importStep(STEP).val().translate(cq.Vector(-12.5, 0, 0))


def loc(origin, shaft, body):
    return cq.Location(cq.Plane(origin=origin, xDir=tuple(-b for b in body), normal=shaft))


def servo_at(L):
    return _sts.moved(L)


def servo_clearance():
    """Servo solid grown by `fit` (union of offset copies) + horn swing discs."""
    c = cq.Workplane().add(_sts)
    for d in [(fit, 0, 0), (-fit, 0, 0), (0, fit, 0), (0, -fit, 0), (0, 0, fit), (0, 0, -fit)]:
        c = c.union(cq.Workplane().add(_sts.translate(cq.Vector(*d))))
    horns = (cq.Workplane("XY").circle(11.5).extrude(6).translate((0, 0, 15.5))
             .union(cq.Workplane("XY").circle(11.5).extrude(-6).translate((0, 0, -15.3))))
    return c.union(horns)


_clear = servo_clearance()


def cradle():
    """Sleeve around the case, open at the horn end, 4 screw holes per face."""
    x0 = CASE_X0 - fit - wall
    x1 = -3.0
    z = CASE_Z + fit
    y = CASE_Y + fit
    outer = cq.Workplane("XY").box(x1 - x0, 2 * (y + wall), 2 * (z + wall)).translate(((x0 + x1) / 2, 0, 0))
    body = outer.cut(_clear)
    # inner pocket (case + raised bosses already removed by _clear); make sure the sleeve is hollow
    body = body.cut(cq.Workplane("XY").box(x1 - x0 - wall, 2 * y, 2 * z).translate(((x0 + wall + x1) / 2 + 0.01, 0, 0)))
    # The U-bracket that drives this servo's horns swings within u_span of the axis.
    # Keep 0.5 mm clearance to it: trim the front plate, thin the rear plate there.
    sweep_x = -(u_span + 1.0)
    body = body.cut(cq.Workplane("XY").box(-sweep_x + 1, 60, 5).translate(((sweep_x - 1) / 2 + 0.5, 0, FRONT_HORN_Z - 0.5 + 2.5)))
    body = body.cut(cq.Workplane("XY").box(-sweep_x + 1, 60, 8).translate(((sweep_x - 1) / 2 + 0.5, 0, REAR_HORN_Z + 0.5 - 4)))
    for (hx, hy) in CASE_HOLES_TOP:
        body = body.cut(cq.Workplane("XY").center(hx, hy).circle(case_hole_d / 2).extrude(10).translate((0, 0, z - 1)))
        if hx > sweep_x:   # sunk screw head inside the swing zone
            body = body.cut(cq.Workplane("XY").center(hx, hy).circle(2.2).extrude(5).translate((0, 0, FRONT_HORN_Z - 1.9)))
    for (hx, hy) in CASE_HOLES_BOT:
        if hx > sweep_x:
            continue        # plate is too thin here for a screw head; the far holes carry the load
        body = body.cut(cq.Workplane("XY").center(hx, hy).circle(case_hole_d / 2).extrude(-10).translate((0, 0, -z + 1)))
    # connector + cable window on the bottom face
    body = body.cut(cq.Workplane("XY").box(10, 20, 10).translate((-14.1, 0, -z - 3)))
    return body


def u_bracket(base_dir_deg):
    """U-bracket gripping both horns; base points along local angle base_dir_deg."""
    zf0, zf1 = FRONT_HORN_Z, FRONT_HORN_Z + arm_t
    zr0, zr1 = REAR_HORN_Z - arm_t, REAR_HORN_Z

    def arm(z0, z1, centre_hole):
        a = (cq.Workplane("XY").circle(u_width / 2).extrude(z1 - z0)
             .union(cq.Workplane("XY").center(u_reach / 2 + 2, 0).rect(u_reach + 4, u_width).extrude(z1 - z0))
             .translate((0, 0, z0)))
        a = a.cut(cq.Workplane("XY").circle(centre_hole / 2).extrude(30).translate((0, 0, z0 - 10)))
        pts = [(horn_bolt, horn_bolt), (horn_bolt, -horn_bolt), (-horn_bolt, horn_bolt), (-horn_bolt, -horn_bolt)]
        a = a.cut(cq.Workplane("XY").pushPoints(pts).circle(horn_hole_d / 2).extrude(30).translate((0, 0, z0 - 10)))
        return a

    u = arm(zf0, zf1, 10.0).union(arm(zr0, zr1, 8.0))
    base = cq.Workplane("XY").box(u_base_t, u_width, zf1 - zr0).translate((u_reach + u_base_t / 2, 0, (zf1 + zr0) / 2))
    u = u.union(base)
    return u.rotate((0, 0, 0), (0, 0, 1), base_dir_deg)


def to_global(part, L):
    return part.val().moved(L)


# ============================================================
# BUILD ONE LEG
# ============================================================
def build_leg(s):
    y = s * leg_spacing / 2
    L = {
        "yaw":   loc((0, y, hip_yaw_z), (0, 0, -1), (-1, 0, 0)),
        "roll":  loc((0, y, hip_roll_z), (1, 0, 0), (0, -s, 0)),
        "pitch": loc((0, y, hip_pitch_z), (0, s, 0), (0, 0, -1)),
        "knee":  loc((0, y, knee_z), (0, s, 0), (0, 0, -1)),
        "ankle": loc((0, y, ankle_z), (0, s, 0), (0, 0, 1)),
    }
    servos = {k: servo_at(v) for k, v in L.items()}

    # U-bracket base directions, expressed in each servo's local frame
    def local_angle(Lx, global_dir):
        t = Lx.wrapped.Transformation()
        import OCP.gp as gp
        v = gp.gp_Vec(*global_dir).Transformed(t.Inverted())
        return math.degrees(math.atan2(v.Y(), v.X()))

    # hip_yaw_link: plate on the yaw horn + roll cradle
    plate = (cq.Workplane("XY").circle(11.0).extrude(yaw_plate_t)
             .translate((0, 0, FRONT_HORN_Z)))
    plate = plate.cut(cq.Workplane("XY").circle(5).extrude(20).translate((0, 0, FRONT_HORN_Z - 5)))
    plate = plate.cut(cq.Workplane("XY").pushPoints([(horn_bolt, horn_bolt), (horn_bolt, -horn_bolt),
                                                      (-horn_bolt, horn_bolt), (-horn_bolt, -horn_bolt)])
                      .circle(horn_hole_d / 2).extrude(20).translate((0, 0, FRONT_HORN_Z - 5)))
    yaw_plate_g = to_global(plate, L["yaw"])
    roll_cradle_g = to_global(cradle(), L["roll"])
    # web joining plate and cradle top
    web = cq.Workplane("XY").box(30, 30, 4).translate((0, y, roll_case_top + 0.5)).val()
    hip_yaw_link = cq.Workplane().add(yaw_plate_g).union(cq.Workplane().add(roll_cradle_g)).union(cq.Workplane().add(web))
    hip_yaw_link = hip_yaw_link.cut(cq.Workplane().add(_clear.val().moved(L["roll"])))
    # relief for the yaw horn's centre screw head
    hip_yaw_link = hip_yaw_link.cut(cq.Workplane("XY").circle(4.0).extrude(10).translate((0, y, roll_case_top + 0.05)))

    # hip_cross: roll U (base down) + pitch U (base up)
    roll_u = to_global(u_bracket(local_angle(L["roll"], (0, 0, -1))), L["roll"])
    pitch_u = to_global(u_bracket(local_angle(L["pitch"], (0, 0, 1))), L["pitch"])
    hip_cross = cq.Workplane().add(roll_u).union(cq.Workplane().add(pitch_u))

    # thigh: pitch servo cradle + knee U (base up)
    thigh = (cq.Workplane().add(to_global(cradle(), L["pitch"]))
             .union(cq.Workplane().add(to_global(u_bracket(local_angle(L["knee"], (0, 0, 1))), L["knee"]))))
    thigh = thigh.cut(cq.Workplane().add(_clear.val().moved(L["pitch"])))

    # shin: knee cradle + ankle cradle back to back
    shin = (cq.Workplane().add(to_global(cradle(), L["knee"]))
            .union(cq.Workplane().add(to_global(cradle(), L["ankle"]))))
    shin = shin.cut(cq.Workplane().add(_clear.val().moved(L["knee"]))).cut(cq.Workplane().add(_clear.val().moved(L["ankle"])))

    # foot: ankle U (base down) + sole plate
    foot_u = to_global(u_bracket(local_angle(L["ankle"], (0, 0, -1))), L["ankle"])
    sole = (cq.Workplane("XY").box(foot_len, foot_w, sole_t).edges("|Z").fillet(12)
            .translate((12, y + s * 4, pad_t + sole_t / 2)))
    foot = cq.Workplane().add(foot_u).union(sole)

    printed = {"hip_yaw_link": hip_yaw_link, "hip_cross": hip_cross, "thigh": thigh, "shin": shin, "foot": foot}
    return servos, printed


if __name__ == "__main__":
    print(f"Joint heights: ankle {ankle_z:.1f}, knee {knee_z:.1f}, hip pitch {hip_pitch_z:.1f}, "
          f"hip roll {hip_roll_z:.1f}, hip yaw {hip_yaw_z:.1f} mm")
    print(f"Thigh {hip_pitch_z - knee_z:.1f} mm, shin {knee_z - ankle_z:.1f} mm")
    servos, printed = build_leg(-1)
    # fit check: printed parts must not overlap servo cases (horn contact faces excluded by design)
    for pn, part in printed.items():
        bb = part.val().BoundingBox()
        worst = 0.0
        for sn, sv in servos.items():
            inter = part.intersect(cq.Workplane().add(sv))
            v = sum(x.Volume() for x in inter.vals()) if inter.vals() else 0.0
            if v > 0.5:
                print(f"  OVERLAP {pn} x {sn}: {v:.1f} mm3")
            worst = max(worst, v)
        print(f"{pn:13s} {bb.xlen:6.1f} x {bb.ylen:6.1f} x {bb.zlen:6.1f} mm  vol {part.val().Volume() / 1000:5.1f} cm3  "
              f"valid={part.val().isValid()}  max overlap {worst:.2f} mm3")
        cq.exporters.export(part, f"{OUTDIR}/leg_R_{pn}.stl", tolerance=0.02, angularTolerance=0.15)
    assy = cq.Assembly(name="momoo_leg_R")
    for sn, sv in servos.items():
        assy.add(sv, name=f"servo_{sn}", color=cq.Color(0.1, 0.1, 0.11))
    for pn, part in printed.items():
        assy.add(part.val(), name=pn, color=cq.Color(0.9, 0.5, 0.82))
    from cadquery.occ_impl.exporters.assembly import exportGLTF
    exportGLTF(assy, f"{OUTDIR}/leg_R.glb", binary=True)
    print("wrote leg_R.glb")
