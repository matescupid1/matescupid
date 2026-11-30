"""
Momoo walking robot - Phase 2b: torso, arms, neck and cube head.

Reuses the servo cradle + double-sided U-bracket system from momoo_leg.py.
Frame: X forward, Y left, Z up, mm, sole at Z = 0.

Printed parts
  torso_lower      floor with hip-yaw servo cradles, battery bay, switch + charge port
  torso_upper      shoulder + neck servo cradles, Pi 5 standoffs, speaker grill
  {R,L}_shoulder_link  shoulder-pitch horn plate + shoulder-roll cradle
  {R,L}_upper_arm      shoulder-roll U-bracket + elbow cradle
  {R,L}_forearm        elbow U-bracket + hand
  neck_link        neck-yaw horn plate + spacer + neck-pitch U-bracket
  head_floor       neck-pitch cradle + head floor plate
  head_shell       Momoo cube head (open front + bottom)
  head_face        face plate with screen window and camera hole
"""
import os
import sys
import math
import runpy
import contextlib
import io
import cadquery as cq

STEP = sys.argv[1] if len(sys.argv) > 1 else "STS3215_03a.step"
OUTDIR = sys.argv[2] if len(sys.argv) > 2 else "out"
HERE = os.path.dirname(os.path.abspath(__file__))
sys.argv = ["momoo_leg.py", STEP, OUTDIR]
with contextlib.redirect_stdout(io.StringIO()):
    L = runpy.run_path(os.path.join(HERE, "momoo_leg.py"), run_name="lib")

loc, cradle, u_bracket, to_global = L["loc"], L["cradle"], L["u_bracket"], L["to_global"]
servo_at, _clear = L["servo_at"], L["_clear"]
FRONT_HORN_Z, horn_bolt, horn_hole_d = L["FRONT_HORN_Z"], L["horn_bolt"], L["horn_hole_d"]
hip_yaw_z = L["hip_yaw_z"]

# ============================================================
# PARAMETERS
# ============================================================
wall = 2.5
TX0, TX1 = -52.0, 50.0           # torso back / front
TY = 73.0                         # torso half width
CR_OUT = 15.9 + 0.25 + 2.5        # servo axis to outside of a cradle face plate
TZ0 = hip_yaw_z - CR_OUT          # torso floor = yaw cradle horn-side plate
ZS = 290.0                        # split between lower and upper torso
torso_r = 12.0                    # rounded vertical edges

shoulder_z = 330.0
shoulder_yc = TY - CR_OUT         # shoulder pitch servo centre (cradle plate flush with side wall)
arm_y = 97.0                      # arm centre line (forearm clears the torso)
neck_z = 337.0                    # neck yaw servo centre
TZ1 = neck_z + CR_OUT             # torso top = neck cradle plate
neck_pitch_z = TZ1 + 35.0         # high enough for +-25 deg nod without hitting the torso
head_size = 100.0
head_z0 = neck_pitch_z - 15.0
head_wall = 2.4
head_r = 10.0

# 2.4" SPI LCD (verify against your module before printing)
screen_view = (49.0, 37.0)        # visible window (w x h)
screen_pcb = (62.0, 44.0, 4.5)    # pocket behind the face plate
screen_z = head_z0 + 45.0
cam_hole_d = 8.5                  # Raspberry Pi Camera Module 3 lens
cam_z = head_z0 + 80.0

pi_holes = [(-29.0, -24.5), (29.0, -24.5), (-29.0, 24.5), (29.0, 24.5)]   # Pi 5 (y, z offsets)
pi_center_z = 320.0
insert_d = 4.0                    # M3 heat-set insert hole
screw_d = 3.4


def W(shape):
    return cq.Workplane().add(shape)


def rbox(x0, x1, y0, y1, z0, z1, r):
    b = cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0).translate(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
    return b.edges("|Z").fillet(r) if r > 0 else b


def horn_plate(Lx, r=11.0, t=3.0, extra=None):
    p = cq.Workplane("XY").circle(r).extrude(t).translate((0, 0, FRONT_HORN_Z))
    p = p.cut(cq.Workplane("XY").circle(4.0).extrude(20).translate((0, 0, FRONT_HORN_Z - 5)))
    pts = [(horn_bolt, horn_bolt), (horn_bolt, -horn_bolt), (-horn_bolt, horn_bolt), (-horn_bolt, -horn_bolt)]
    p = p.cut(cq.Workplane("XY").pushPoints(pts).circle(horn_hole_d / 2).extrude(20).translate((0, 0, FRONT_HORN_Z - 5)))
    return W(to_global(p, Lx))


def local_angle(Lx, global_dir):
    import OCP.gp as gp
    v = gp.gp_Vec(*global_dir).Transformed(Lx.wrapped.Transformation().Inverted())
    return math.degrees(math.atan2(v.Y(), v.X()))


def clear(Lx):
    return W(_clear.val().moved(Lx))


# ============================================================
# SERVO PLACEMENTS
# ============================================================
S = {}
for side, s in (("R", -1), ("L", 1)):
    S[f"{side}_hip_yaw"] = loc((0, s * L["leg_spacing"] / 2, hip_yaw_z), (0, 0, -1), (-1, 0, 0))
    S[f"{side}_shoulder_pitch"] = loc((0, s * shoulder_yc, shoulder_z), (0, s, 0), (0, 0, -1))
    S[f"{side}_shoulder_roll"] = loc((0, s * arm_y, shoulder_z), (1, 0, 0), (0, 0, 1))
S["neck_yaw"] = loc((0, 0, neck_z), (0, 0, 1), (1, 0, 0))
S["neck_pitch"] = loc((0, 0, neck_pitch_z), (0, 1, 0), (0, 0, 1))
roll_u_bottom = shoulder_z - L["u_span"]
elbow_z = roll_u_bottom - (-L["CASE_X0"] + L["fit"] + wall)
for side, s in (("R", -1), ("L", 1)):
    S[f"{side}_elbow"] = loc((0, s * arm_y, elbow_z), (0, s, 0), (0, 0, 1))
servos = {k: servo_at(v) for k, v in S.items()}

# ============================================================
# TORSO
# ============================================================
outer = rbox(TX0, TX1, -TY, TY, TZ0, TZ1, torso_r)
outer = outer.faces(">Z").edges().fillet(6)
inner = rbox(TX0 + wall, TX1 - wall, -TY + wall, TY - wall, TZ0 + wall, TZ1 - wall, torso_r - wall)
shell = outer.cut(inner)

lower_cut = cq.Workplane("XY").box(400, 400, ZS - TZ0 + 10).translate((0, 0, (TZ0 - 10 + ZS) / 2))
torso_lower = shell.intersect(lower_cut)
torso_upper = shell.cut(lower_cut)

# alignment lip on the lower half (slides inside the upper half)
lip = (rbox(TX0 + wall + 0.2, TX1 - wall - 0.2, -TY + wall + 0.2, TY - wall - 0.2, ZS - 2, ZS + 5, torso_r - wall - 0.2)
       .cut(rbox(TX0 + wall + 1.8, TX1 - wall - 1.8, -TY + wall + 1.8, TY - wall - 1.8, ZS - 3, ZS + 6, torso_r - wall - 1.8)))
torso_lower = torso_lower.union(lip)

# corner screw posts: insert in the lower half, clearance hole in the upper half
posts = [(TX0 + 9, -TY + 9), (TX0 + 9, TY - 9), (TX1 - 9, -TY + 9), (TX1 - 9, TY - 9)]
for (x, y) in posts:
    torso_lower = torso_lower.union(cq.Workplane("XY").center(x, y).circle(4.5).extrude(ZS - TZ0 - wall).translate((0, 0, TZ0 + wall)))
    torso_lower = torso_lower.cut(cq.Workplane("XY").center(x, y).circle(insert_d / 2).extrude(8).translate((0, 0, ZS - 7.9)))
    torso_upper = torso_upper.union(cq.Workplane("XY").center(x, y).circle(4.5).extrude(20).translate((0, 0, ZS + 0.3)))
    torso_upper = torso_upper.cut(cq.Workplane("XY").center(x, y).circle(screw_d / 2).extrude(25).translate((0, 0, ZS)))
    torso_upper = torso_upper.cut(cq.Workplane("XY").center(x, y).circle(3.2).extrude(15).translate((0, 0, ZS + 8)))  # screwdriver access

# lower: hip yaw cradles (their horn plates are the floor), switch + charge port in the back
for side in "RL":
    torso_lower = torso_lower.union(W(to_global(cradle(), S[f"{side}_hip_yaw"])))
for side in "RL":
    torso_lower = torso_lower.cut(clear(S[f"{side}_hip_yaw"]))
torso_lower = torso_lower.cut(cq.Workplane("YZ").center(-22, 262).rect(19.5, 13.5).extrude(10).translate((TX0 - 2, 0, 0)))   # rocker switch
torso_lower = torso_lower.cut(cq.Workplane("YZ").center(22, 262).rect(16.5, 8.5).extrude(10).translate((TX0 - 2, 0, 0)))    # XT30 charge port
# battery bay rails (3S LiPo ~106 x 34 x 24 lies across the front)
for y in (-56, 56):
    torso_lower = torso_lower.union(cq.Workplane("XY").box(30, 3, 8).translate((32, y, TZ0 + wall + 4)))
torso_lower = torso_lower.cut(cq.Workplane("XZ").pushPoints([(16, 245), (16, 262)]).rect(4, 3).extrude(200, both=True))  # strap slots

# upper: shoulder + neck cradles, Pi 5 standoffs, speaker grill, vents
for side in "RL":
    torso_upper = torso_upper.union(W(to_global(cradle(), S[f"{side}_shoulder_pitch"])))
torso_upper = torso_upper.union(W(to_global(cradle(), S["neck_yaw"])))
for side in "RL":
    torso_upper = torso_upper.cut(clear(S[f"{side}_shoulder_pitch"]))
torso_upper = torso_upper.cut(clear(S["neck_yaw"]))
for (py, pz) in pi_holes:
    post = cq.Workplane("YZ").center(py, pi_center_z + pz).circle(3.0).extrude(6).translate((TX0 + wall - 0.5, 0, 0))
    hole = cq.Workplane("YZ").center(py, pi_center_z + pz).circle(1.2).extrude(9).translate((TX0 + wall - 1, 0, 0))
    torso_upper = torso_upper.union(post).cut(hole)
grill = [(r * math.cos(a), 306 + r * math.sin(a)) for r, n in ((0, 1), (6, 6), (12, 12)) for a in [2 * math.pi * k / n for k in range(n)]]
torso_upper = torso_upper.cut(cq.Workplane("YZ").pushPoints(grill).circle(1.5).extrude(10).translate((TX1 - 5, 0, 0)))
torso_upper = torso_upper.cut(cq.Workplane("YZ").pushPoints([(y, 300) for y in (-30, -15, 15, 30)]).slot2D(20, 4, 90).extrude(10).translate((TX0 - 2, 0, 0)))
# cable pass-through to the head (beside the neck servo)
torso_upper = torso_upper.cut(cq.Workplane("XY").center(-20, 22).rect(14, 10).extrude(10).translate((0, 0, TZ1 - 8)))

# ============================================================
# ARMS
# ============================================================
parts = {}
for side, s in (("R", -1), ("L", 1)):
    Lp, Lr, Le = S[f"{side}_shoulder_pitch"], S[f"{side}_shoulder_roll"], S[f"{side}_elbow"]
    disc = horn_plate(Lp)
    rc = W(to_global(cradle(), Lr))
    inner_wall_y = s * (arm_y - CR_OUT + 2.5)
    bridge = cq.Workplane("XY").box(24, abs(inner_wall_y - s * (TY + 3.0)) + 1.0, 30).translate(
        (0, (inner_wall_y + s * (TY + 3.0)) / 2, shoulder_z + 8))
    link = disc.union(rc).union(bridge).cut(clear(Lr))
    parts[f"{side}_shoulder_link"] = link

    ru = W(to_global(u_bracket(local_angle(Lr, (0, 0, -1))), Lr))
    upper = ru.union(W(to_global(cradle(), Le))).cut(clear(Le))
    parts[f"{side}_upper_arm"] = upper

    eu = W(to_global(u_bracket(local_angle(Le, (0, 0, -1))), Le))
    hz = elbow_z - L["u_span"]
    hand = (cq.Workplane("XY").box(30, 26, 48).edges("|Y").fillet(10).edges("|X").fillet(4)
            .translate((4, s * arm_y, hz - 24 + 1)))
    parts[f"{side}_forearm"] = eu.union(hand)

# ============================================================
# NECK + HEAD
# ============================================================
Ly, Lpn = S["neck_yaw"], S["neck_pitch"]
neck_plate_top = neck_z + FRONT_HORN_Z + 3.0
pitch_u_bottom = neck_pitch_z - L["u_span"]
spacer = cq.Workplane("XY").circle(11).extrude(pitch_u_bottom - neck_plate_top + 0.5).translate((0, 0, neck_plate_top - 0.25))
spacer = spacer.cut(cq.Workplane("XY").circle(4).extrude(6).translate((0, 0, neck_plate_top - 1)))   # screw-head relief
neck_link = horn_plate(Ly).union(spacer).union(W(to_global(u_bracket(local_angle(Lpn, (0, 0, -1))), Lpn)))
parts["neck_link"] = neck_link

hx0, hx1 = -head_size / 2, head_size / 2
hy = head_size / 2
hz0, hz1 = head_z0, head_z0 + head_size
head_outer = rbox(hx0, hx1, -hy, hy, hz0, hz1, head_r).faces(">Z or <Z").edges().fillet(5)
head_inner = rbox(hx0 + head_wall, hx1 + 5, -hy + head_wall, hy - head_wall, hz0 - 5, hz1 - head_wall, head_r - head_wall)
head_shell = head_outer.cut(head_inner)
# face plate seat: shell is open at the front; face plate screws to 4 inner tabs
face_t = 3.0
for (y, z) in [(-hy + 9, hz0 + 12), (hy - 9, hz0 + 12), (-hy + 9, hz1 - 12), (hy - 9, hz1 - 12)]:
    tab = cq.Workplane("YZ").center(y, z).circle(5).extrude(8).translate((hx1 - face_t - 8, 0, 0))
    head_shell = head_shell.union(tab).cut(cq.Workplane("YZ").center(y, z).circle(1.1).extrude(12).translate((hx1 - 12, 0, 0)))
# floor tabs (head floor screws up into these)
for (x, y) in [(hx0 + 10, -hy + 10), (hx0 + 10, hy - 10), (hx1 - 16, -hy + 10), (hx1 - 16, hy - 10)]:
    head_shell = head_shell.union(cq.Workplane("XY").center(x, y).circle(4.5).extrude(10).translate((0, 0, hz0 + 3.2)))
    head_shell = head_shell.cut(cq.Workplane("XY").center(x, y).circle(1.1).extrude(12).translate((0, 0, hz0)))
head_shell = head_shell.cut(cq.Workplane("XY").center(0, 0).circle(1.6).extrude(5).translate((0, 0, hz1 - 3)))  # mic port
parts["head_shell"] = head_shell

face_h = head_size - head_wall - 0.6
face = (cq.Workplane("YZ").center(0, hz0 + 0.3 + face_h / 2).rect(2 * (hy - head_wall - 0.3), face_h).extrude(face_t)
        .edges("|X").fillet(head_r - head_wall).translate((hx1 - face_t, 0, 0)))
face = face.cut(cq.Workplane("YZ").center(0, screen_z).rect(*screen_view).extrude(10).translate((hx1 - 5, 0, 0)))
face = face.cut(cq.Workplane("YZ").center(0, screen_z).rect(screen_pcb[0], screen_pcb[1]).extrude(1.6).translate((hx1 - face_t - 0.01, 0, 0)))
face = face.cut(cq.Workplane("YZ").center(0, cam_z).circle(cam_hole_d / 2).extrude(10).translate((hx1 - 5, 0, 0)))
for (y, z) in [(-hy + 9, hz0 + 12), (hy - 9, hz0 + 12), (-hy + 9, hz1 - 12), (hy - 9, hz1 - 12)]:
    face = face.cut(cq.Workplane("YZ").center(y, z).circle(1.3).extrude(10).translate((hx1 - 5, 0, 0)))
parts["head_face"] = face

floor = rbox(hx0 + head_wall + 0.3, hx1 - face_t - 0.3, -hy + head_wall + 0.3, hy - head_wall - 0.3, hz0, hz0 + 3.0, head_r - head_wall)
floor = floor.cut(cq.Workplane("XY").box(62, 50, 10).translate((0, 0, hz0)))        # opening for the neck U-bracket
for (x, y) in [(hx0 + 10, -hy + 10), (hx0 + 10, hy - 10), (hx1 - 16, -hy + 10), (hx1 - 16, hy - 10)]:
    floor = floor.cut(cq.Workplane("XY").center(x, y).circle(1.4).extrude(10).translate((0, 0, hz0 - 1)))
pc = W(to_global(cradle(), Lpn))
ribs = cq.Workplane("XY").box(12, 70, neck_pitch_z + 12 - hz0).translate((-26, 0, (hz0 + neck_pitch_z + 12) / 2))
head_floor = floor.union(pc).union(ribs).cut(clear(Lpn))
parts["head_floor"] = head_floor

for side in "RL":
    torso_lower = torso_lower.cut(clear(S[f"{side}_shoulder_pitch"]))
torso_lower = torso_lower.cut(torso_upper)
parts["torso_lower"] = torso_lower
parts["torso_upper"] = torso_upper

if __name__ == "__main__":
    os.makedirs(OUTDIR, exist_ok=True)
    print(f"torso {TX1 - TX0:.0f} x {2 * TY:.0f} x {TZ1 - TZ0:.0f} mm, head top at {hz1:.0f} mm")
    print(f"joints: shoulder {shoulder_z:.1f}, elbow {elbow_z:.1f}, neck yaw {neck_z:.1f}, neck pitch {neck_pitch_z:.1f} mm")
    for pn, part in parts.items():
        v = part.val()
        bb = v.BoundingBox()
        worst = 0.0
        for sn, sv in servos.items():
            inter = part.intersect(W(sv))
            vol = sum(x.Volume() for x in inter.vals()) if inter.vals() else 0.0
            if vol > 0.5:
                print(f"  OVERLAP {pn} x {sn}: {vol:.1f} mm3")
            worst = max(worst, vol)
        fits = all(d <= 250 for d in sorted([bb.xlen, bb.ylen, bb.zlen])[:2]) and max(bb.xlen, bb.ylen, bb.zlen) <= 250
        print(f"{pn:18s} {bb.xlen:6.1f} x {bb.ylen:6.1f} x {bb.zlen:6.1f} mm  {v.Volume() / 1000:5.1f} cm3  "
              f"valid={v.isValid()}  servo overlap {worst:.2f}  fits A1={fits}")
        cq.exporters.export(part, f"{OUTDIR}/part_{pn}.stl", tolerance=0.03, angularTolerance=0.2)
    # part-vs-part overlaps (pose 0), legs included
    for side, s_ in (("R", -1), ("L", 1)):
        lsv, lp = L["build_leg"](s_)
        for k, v in lp.items():
            parts[f"{side}_{k}"] = v
        servos.update({f"{side}_{k}": v for k, v in lsv.items() if k != "yaw"})
    names = list(parts)
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            a, b = parts[names[i]], parts[names[j]]
            ba, bb_ = a.val().BoundingBox(), b.val().BoundingBox()
            if ba.xmax < bb_.xmin or bb_.xmax < ba.xmin or ba.ymax < bb_.ymin or bb_.ymax < ba.ymin or ba.zmax < bb_.zmin or bb_.zmax < ba.zmin:
                continue
            inter = a.intersect(b)
            vol = sum(x.Volume() for x in inter.vals()) if inter.vals() else 0.0
            if vol > 1.0:
                print(f"  PART OVERLAP {names[i]} x {names[j]}: {vol:.1f} mm3")
    from cadquery.occ_impl.exporters.assembly import exportGLTF
    assy = cq.Assembly(name="momoo_body")
    for sn, sv in servos.items():
        assy.add(sv, name=f"servo_{sn}", color=cq.Color(0.1, 0.1, 0.11))
    for pn, part in parts.items():
        assy.add(part.val(), name=pn, color=cq.Color(0.9, 0.5, 0.82) if pn != "head_face" else cq.Color(0.95, 0.85, 0.92))
    exportGLTF(assy, f"{OUTDIR}/momoo_full.glb", binary=True)
    print("wrote momoo_full.glb")
