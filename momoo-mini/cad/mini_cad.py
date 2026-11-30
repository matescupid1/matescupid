"""
Momoo Mini - parametric CAD (CadQuery).

A ~21 cm walking + talking desk robot with 10 Feetech SCS0009 micro bus servos:
  legs: hip roll, hip pitch, knee, ankle (x2)      head: neck yaw, neck pitch

Joint system for the SCS0009 (no rear horn):
  cradle    - sleeve that holds the servo body; the servo's mounting ears screw onto
              its rim; a printed pivot pin on the bottom lines up with the output shaft
  U-bracket - top arm screws to the round horn, bottom arm turns on the pivot pin,
              so every joint is supported on both sides

Frame: X forward, Y left, Z up, mm. Sole at Z = 0.
Run:  python mini_cad.py out_dir
"""
import math
import os
import sys

import cadquery as cq

OUT = sys.argv[1] if len(sys.argv) > 1 else "out"

# ============================================================
# PARAMETERS
# ============================================================
# --- SCS0009 geometry (measured from Pollen Robotics' AmazingHand model) ---
# servo-local frame: output shaft on +Z through origin, body towards -X
CASE_X0, CASE_X1 = -17.25, 6.05
CASE_Y = 6.05
CASE_Z0, CASE_Z1 = -10.7, 10.6
EAR_X0, EAR_X1 = -21.85, 10.65
EAR_Z0, EAR_Z1 = 6.07, 7.68
EAR_HOLES_X = (-19.55, 8.35)          # mounting-ear screw holes (verify on your servos)
HORN_R = 6.0
HORN_Z1 = 17.73                       # outer face of the round horn

# --- joint system ---
wall = 1.8
fit = 0.25
pin_d, pin_len = 3.0, 3.2             # printed pivot pin under each cradle
u_reach = 13.5                        # U base distance from axis (clears ears + corners)
u_t = 2.4                             # U arm / base thickness
u_w = 13.0                            # U arm width
horn_pocket = 0.8                     # horn disc sits in a shallow pocket in the U arm
horn_screw_d = 2.3                    # horn's centre screw passes through the U arm
horn_pilot_r, horn_pilot_d = 4.0, 1.4 # 2 extra pilot holes (screw through the horn into the arm)
ear_pilot_d = 1.6                     # self-tapping M2 into the cradle rim

# --- robot layout ---
leg_spacing = 46.0
shin_dx = 13.0                        # knee sits forward of the ankle (side-by-side shin)
thigh_dx = -13.0                      # hip pitch sits back over the ankle
foot_len, foot_w, sole_t, pad_t = 62.0, 34.0, 3.0, 1.5
body_w, body_d, body_h = 74.0, 54.0, 58.0
head = 52.0
screen_d, screen_pcb_d = 32.5, 39.5   # 1.28" round GC9A01 display window / board pocket
cam = False

# derived
cradle_floor = CASE_Z0 - fit - wall                   # bottom of cradle (local z)
pin_end = cradle_floor - pin_len
u_top0 = HORN_Z1 - horn_pocket                        # U top arm (with horn pocket)
u_bot1 = cradle_floor - 0.5                           # U bottom arm top face
u_bot0 = u_bot1 - u_t
u_span = u_reach + u_t                                # axis -> outside of U base
cradle_end = -CASE_X0 + fit + wall                    # axis -> outside of cradle back

ankle_z = pad_t + sole_t + u_span
knee_z = ankle_z + 24.0
pitch_z = knee_z + u_span + cradle_end
roll_z = pitch_z + 2 * u_span


# ============================================================
# HELPERS
# ============================================================
def loc(origin, shaft, body):
    return cq.Location(cq.Plane(origin=origin, xDir=tuple(-b for b in body), normal=shaft))


def W(s):
    return cq.Workplane().add(s)


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0).translate(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))


def servo_solid():
    s = box(CASE_X0, CASE_X1, -CASE_Y, CASE_Y, CASE_Z0, CASE_Z1)
    s = s.union(box(EAR_X0, EAR_X1, -CASE_Y, CASE_Y, EAR_Z0, EAR_Z1))
    s = s.union(cq.Workplane("XY").circle(6.0).extrude(3.1).translate((0, 0, CASE_Z1)))
    s = s.union(cq.Workplane("XY").circle(2.0).extrude(1.0).translate((0, 0, 13.6)))
    s = s.union(cq.Workplane("XY").circle(HORN_R).extrude(HORN_Z1 - 14.53).translate((0, 0, 14.53)))
    return s


SERVO = servo_solid()


def clearance():
    """servo grown by `fit` + horn swing space + insertion path from above."""
    g = box(CASE_X0 - fit, CASE_X1 + fit, -CASE_Y - fit, CASE_Y + fit, CASE_Z0 - fit, 40)
    g = g.union(box(EAR_X0 - fit, EAR_X1 + fit, -CASE_Y - fit, CASE_Y + fit, EAR_Z0 - fit, 40))
    g = g.union(cq.Workplane("XY").circle(HORN_R + 1.0).extrude(30).translate((0, 0, CASE_Z1)))
    return g


CLEAR = clearance()


def cradle():
    """Sleeve from the cradle floor up to the ear plane, rim lugs for the ear screws,
    pivot pin under the floor in line with the output shaft."""
    x0, x1 = CASE_X0 - fit - wall, CASE_X1 + fit + wall
    y = CASE_Y + fit + wall
    c = box(x0, x1, -y, y, cradle_floor, EAR_Z0)
    c = c.union(box(EAR_X0 - 1.0, EAR_X1 + 1.0, -y, y, EAR_Z0 - 3.0, EAR_Z0))       # rim lugs under the ears
    c = c.cut(CLEAR)
    for hx in EAR_HOLES_X:
        c = c.cut(cq.Workplane("XY").center(hx, 0).circle(ear_pilot_d / 2).extrude(8).translate((0, 0, EAR_Z0 - 7)))
    c = c.union(cq.Workplane("XY").circle(pin_d / 2).extrude(-pin_len).translate((0, 0, cradle_floor + 0.01)))
    c = c.cut(box(-15, -8, -y - 1, y + 1, cradle_floor - 1, cradle_floor + 3))      # cable exit
    return c


def u_bracket(base_deg):
    """U: top arm on the horn, bottom arm on the pivot pin, base at u_reach."""
    def arm(z0, z1):
        a = (cq.Workplane("XY").circle(u_w / 2).extrude(z1 - z0)
             .union(cq.Workplane("XY").center(u_reach / 2 + 1, 0).rect(u_reach + 2, u_w).extrude(z1 - z0))
             .translate((0, 0, z0)))
        return a
    top = arm(u_top0, u_top0 + u_t + horn_pocket)
    top = top.cut(cq.Workplane("XY").circle(HORN_R + 0.2).extrude(horn_pocket + 0.01).translate((0, 0, u_top0 - 0.01)))
    top = top.cut(cq.Workplane("XY").circle(horn_screw_d / 2).extrude(10).translate((0, 0, u_top0 - 2)))
    top = top.cut(cq.Workplane("XY").pushPoints([(horn_pilot_r, 0), (-horn_pilot_r, 0)]).circle(horn_pilot_d / 2)
                  .extrude(10).translate((0, 0, u_top0 - 2)))
    bot = arm(u_bot0, u_bot1)
    bot = bot.cut(cq.Workplane("XY").circle(pin_d / 2 + 0.2).extrude(10).translate((0, 0, u_bot0 - 2)))
    base = box(u_reach, u_reach + u_t, -u_w / 2, u_w / 2, u_bot0, u_top0 + u_t + horn_pocket)
    return top.union(bot).union(base).rotate((0, 0, 0), (0, 0, 1), base_deg)


def at(part, L):
    return W(part.val().moved(L))


def local_angle(L, gdir):
    import OCP.gp as gp
    v = gp.gp_Vec(*gdir).Transformed(L.wrapped.Transformation().Inverted())
    return math.degrees(math.atan2(v.Y(), v.X()))


# ============================================================
# PLACEMENT
# ============================================================
S = {}
for side, s in (("R", -1), ("L", 1)):
    y = s * leg_spacing / 2
    # shafts point outward so every U-bracket's horn arm is on the outside
    S[f"{side}_hip_roll"] = loc((thigh_dx, y, roll_z), (1, 0, 0), (0, -s, 0))
    S[f"{side}_hip_pitch"] = loc((thigh_dx, y, pitch_z), (0, s, 0), (0, 0, -1))
    S[f"{side}_knee"] = loc((shin_dx, y, knee_z), (0, s, 0), (0, 0, -1))
    S[f"{side}_ankle"] = loc((0, y, ankle_z), (0, s, 0), (0, 0, 1))

body_z0 = roll_z + CASE_Y + fit + wall - 6.0
body_z1 = body_z0 + body_h
neck_yaw_z = body_z1 - (CASE_Z1 + 0.5)          # yaw servo hangs from the body lid, horn above it
S["neck_yaw"] = loc((-4, 0, body_z1 - EAR_Z0 - 0.01 - 0.0), (0, 0, 1), (-1, 0, 0))
neck_pitch_z = body_z1 + (HORN_Z1 - EAR_Z0) + 2.4 + u_span + 0.6   # clears the yaw horn
S["neck_pitch"] = loc((-4, 0, neck_pitch_z), (0, 1, 0), (0, 0, 1))
servos = {k: W(SERVO.val().moved(v)) for k, v in S.items()}

parts = {}
for side, s in (("R", -1), ("L", 1)):
    y = s * leg_spacing / 2
    Lr, Lp, Lk, La = S[f"{side}_hip_roll"], S[f"{side}_hip_pitch"], S[f"{side}_knee"], S[f"{side}_ankle"]
    # hip cross: roll U (base down) + pitch U (base up)
    parts[f"{side}_hip_cross"] = at(u_bracket(local_angle(Lr, (0, 0, -1))), Lr).union(
        at(u_bracket(local_angle(Lp, (0, 0, 1))), Lp))
    # thigh: pitch cradle + knee U (base up) + strap joining them
    th = at(cradle(), Lp).union(at(u_bracket(local_angle(Lk, (0, 0, 1))), Lk))
    th = th.union(box(thigh_dx - 4, shin_dx + 4, y - 7.5, y + 7.5,
                      knee_z + u_reach, pitch_z - cradle_end + 2.5))
    parts[f"{side}_thigh"] = th.cut(at(CLEAR, Lp))
    # shin: knee cradle + ankle cradle side by side
    sh = at(cradle(), Lk).union(at(cradle(), La))
    sh = sh.union(box(-6, shin_dx + 6, y - 7.5, y + 7.5, ankle_z + 8, knee_z - 6))
    parts[f"{side}_shin"] = sh.cut(at(CLEAR, Lk)).cut(at(CLEAR, La))
    # foot: ankle U (base down) + sole
    sole = (cq.Workplane("XY").box(foot_len, foot_w, sole_t).edges("|Z").fillet(8)
            .translate((6, y + s * 3, pad_t + sole_t / 2)))
    parts[f"{side}_foot"] = at(u_bracket(local_angle(La, (0, 0, -1))), La).union(sole)

# body: pelvis + chest box, holds hip-roll cradles, neck-yaw cradle, electronics
bx0, bx1 = -body_d / 2 - 6, body_d / 2 - 6
outer = box(bx0, bx1, -body_w / 2, body_w / 2, body_z0, body_z1).edges("|Z").fillet(10).faces(">Z").edges().fillet(4)
inner = box(bx0 + 2, bx1 - 2, -body_w / 2 + 2, body_w / 2 - 2, body_z0 + 2, body_z1 + 5).edges("|Z").fillet(8)
body = outer.cut(inner)
for side in "RL":
    body = body.union(at(cradle(), S[f"{side}_hip_roll"]))
for k in ("R_hip_roll", "L_hip_roll", "neck_yaw"):
    body = body.cut(at(CLEAR, S[k]))
# openings for the hip-roll U-brackets below the body
for side, s in (("R", -1), ("L", 1)):
    body = body.cut(box(thigh_dx - 22, thigh_dx + 22, s * leg_spacing / 2 - 9, s * leg_spacing / 2 + 9, body_z0 - 1, body_z0 + 3))
# back: USB-C charge + switch, speaker grill on the front
body = body.cut(cq.Workplane("YZ").center(-14, body_z0 + 30).rect(12, 7).extrude(10).translate((bx0 - 3, 0, 0)))
body = body.cut(cq.Workplane("YZ").center(14, body_z0 + 30).rect(9, 5).extrude(10).translate((bx0 - 3, 0, 0)))
grill = [(r * math.cos(a), body_z0 + 22 + r * math.sin(a)) for r, n in ((0, 1), (4, 6), (8, 10)) for a in [2 * math.pi * k / n for k in range(n)]]
body = body.cut(cq.Workplane("YZ").pushPoints(grill).circle(1.1).extrude(10).translate((bx1 - 4, 0, 0)))
parts["body"] = body

lid = box(bx0 + 2.2, bx1 - 2.2, -body_w / 2 + 2.2, body_w / 2 - 2.2, body_z1 - 2, body_z1).edges("|Z").fillet(7.8)
lid = lid.union(at(cradle(), S["neck_yaw"]).intersect(box(-60, 60, -60, 60, body_z1 - 30, body_z1))).cut(at(CLEAR, S["neck_yaw"]))
lid = lid.cut(cq.Workplane("XY").center(14, 18).rect(10, 6).extrude(10).translate((0, 0, body_z1 - 5)))   # cable to head
parts["body_lid"] = lid

# neck: yaw horn plate + pitch U
Ly, Lpn = S["neck_yaw"], S["neck_pitch"]
yaw_horn_top = body_z1 - EAR_Z0 + HORN_Z1
plate = cq.Workplane("XY").circle(8).extrude(2.4).translate((-4, 0, yaw_horn_top - horn_pocket))
plate = plate.cut(cq.Workplane("XY").circle(HORN_R + 0.2).extrude(horn_pocket).translate((-4, 0, yaw_horn_top - horn_pocket)))
plate = plate.cut(cq.Workplane("XY").circle(horn_screw_d / 2).extrude(10).translate((-4, 0, yaw_horn_top - 3)))
pitch_u = at(u_bracket(local_angle(Lpn, (0, 0, -1))), Lpn)
column = box(-4 - 6, -4 + 6, -6, 6, yaw_horn_top + 1.0, neck_pitch_z - u_reach + 0.5)
parts["neck"] = plate.union(column).union(pitch_u)

# head: cube with round screen face; pitch cradle inside
hz0 = neck_pitch_z - 8
hx0, hx1 = -head / 2 - 4, head / 2 - 4
h_outer = box(hx0, hx1, -head / 2, head / 2, hz0, hz0 + head).edges().fillet(7)
h_inner = box(hx0 + 1.8, hx1 - 1.8, -head / 2 + 1.8, head / 2 - 1.8, hz0 + 1.8, hz0 + head - 1.8).edges().fillet(5)
hd = h_outer.cut(h_inner)
hd = hd.cut(box(-4 - 16, -4 + 16, -20, 20, hz0 - 1, hz0 + 3))                              # neck opening
hd = hd.cut(cq.Workplane("YZ").center(0, hz0 + head / 2 + 2).circle(screen_d / 2).extrude(10).translate((hx1 - 4, 0, 0)))
hd = hd.union(cq.Workplane("YZ").center(0, hz0 + head / 2 + 2).circle(screen_pcb_d / 2 + 1.6).circle(screen_pcb_d / 2)
              .extrude(4).translate((hx1 - 1.8 - 4, 0, 0)))                                   # screen seat ring
hd = hd.cut(cq.Workplane("XY").circle(1.0).extrude(5).translate((-4, 0, hz0 + head - 3)))   # mic hole
pc = at(cradle(), Lpn)
hd = hd.union(pc).union(box(-4 - 8, -4 + 8, -9, 9, neck_pitch_z + 16, hz0 + head - 1.0))   # pillar to the head top
hd = hd.cut(at(CLEAR, Lpn))
# split line: head prints as a bottom shell + top cap (glue or 2 screws), so no supports inside
cap_z = hz0 + head - 14
parts["head"] = hd.intersect(box(-99, 99, -99, 99, hz0 - 5, cap_z))
parts["head_cap"] = hd.intersect(box(-99, 99, -99, 99, cap_z, hz0 + head + 5))

if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    print(f"joints: ankle {ankle_z:.1f}  knee {knee_z:.1f}  hip pitch {pitch_z:.1f}  hip roll {roll_z:.1f}  "
          f"neck pitch {neck_pitch_z:.1f}  -> total height ~{hz0 + head:.0f} mm")
    bad = 0
    for pn, p in parts.items():
        v = p.val()
        bb = v.BoundingBox()
        ov = 0.0
        for sn, sv in servos.items():
            i = p.intersect(sv)
            vol = sum(x.Volume() for x in i.vals()) if i.vals() else 0
            if vol > 0.3:
                print(f"   OVERLAP {pn} x servo {sn}: {vol:.1f} mm3"); bad += 1
            ov = max(ov, vol)
        print(f"{pn:14s} {bb.xlen:5.1f} x {bb.ylen:5.1f} x {bb.zlen:5.1f} mm  {v.Volume() / 1000:5.1f} cm3  valid={v.isValid()}")
        cq.exporters.export(p, f"{OUT}/{pn}.stl", tolerance=0.02, angularTolerance=0.15)
    names = list(parts)
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            it = parts[names[i]].intersect(parts[names[j]])
            vol = sum(x.Volume() for x in it.vals()) if it.vals() else 0
            if vol > 0.5:
                print(f"   PART OVERLAP {names[i]} x {names[j]}: {vol:.1f} mm3"); bad += 1
    print("FIT CHECK:", "OK" if bad == 0 else f"{bad} problems")
    from cadquery.occ_impl.exporters.assembly import exportGLTF
    a = cq.Assembly(name="momoo_mini")
    for k, v in servos.items():
        a.add(v.val(), name=f"servo_{k}", color=cq.Color(0.1, 0.1, 0.11))
    for k, v in parts.items():
        a.add(v.val(), name=k, color=cq.Color(0.95, 0.88, 0.92) if k.startswith("head") else cq.Color(0.9, 0.5, 0.82))
    exportGLTF(a, f"{OUT}/momoo_mini.glb", binary=True)
