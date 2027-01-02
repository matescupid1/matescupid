"""
Momoo Pocket - procedural CAD. One file makes everything: printable STL + STEP parts, the
clearance report, and the robot description + meshes the simulator trains on.

    python pocket_gen.py            (pip install cadquery trimesh)

Units mm.  x = forward, y = robot's left, z = up, torso bottom = 0.
Built around the NOVA electronics: 7x MG90S, XIAO ESP32S3 Sense, 0.96" OLED, VL53L0X,
TTP223, MPU-6050, TP4056, 40x30x8 LiPo.

Every servo sits in a "well" sunk into the OUTSIDE of its part: push it in, two screws,
done. No screw is hidden inside the body.
"""
import json
import math
import os
import sys

import cadquery as cq
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

# =============================================================== SPEC (change these)
TOL = 0.0               # extra servo clearance per side; fit test too tight -> 0.15
SV = dict(L=22.8, W=12.2, flange_L=32.2, flange_T=2.5, seat=16.0,     # MG90S, heights from its bottom
          case_top=22.7, boss_top=28.5, horn_face=30.5, shaft_off=5.5, screw=13.9)
GAP = 5.0               # visible gap between a part and the part its horn turns
HORN_T, HORN_LEN, HORN_TIP, HORN_HUB = 2.0, 34.6, 5.2, 8.0          # double-arm horn pocket
WALL = 1.8
T_X, T_Y, T_Z = 50.0, 69.0, 65.0                                     # torso size
SPLIT_X = -15.0
SHO_X, SHO_Z = 1.0, 50.0
NECK_X = 7.5
# legs: the hip servo lies across the thigh and swings it on a side plate; the ankle servo hides in the boot
LEG_C = 16.4             # middle of a leg, sideways
HIP_Z, HIP_R = -15.0, 13.8       # hip axis below the torso, radius of the round leg top
LEG_IN, LEG_OUT, PLATE_Y = 1.0, 31.7, 32.7     # leg from/to, inner face of the hip side plate
LEG_D = 12.0             # half the depth of a leg
LEG_BOT = -43.0          # underside of the leg in the middle; rises 18 degrees to the sides
ANK_Z = LEG_BOT - 10.3   # ankle axis, inside the boot
ROOF_Z = ANK_Z + 8.4     # top of the boot
SOLE_Z = ANK_Z - 6.4     # the sole plate starts here
SOLE_T = 2.6
GROUND = SOLE_Z - SOLE_T
BOOT_X0, BOOT_X1, BOOT_IN, BOOT_OUT = -38.0, 42.0, 14.0, 24.2     # long boots: it stands up over them after a fall
ANK_X = -1.0             # where the leg's shin plate meets the ankle servo
ARM_L = 54.0             # not longer: pushing up with longer arms tips it onto its head instead of its feet
HEAD_X, HEAD_Y, HEAD_Z = 42.0, 54.0, 50.0
HEAD_CX, HEAD_SPLIT = 1.0, -13.0
DENSITY, FILL = 1.24, 0.88      # PLA, average fill of 4 walls + 25 % infill
RANGES = dict(hip_pitch=90, ankle_roll=18, shoulder_pitch=90, neck_yaw=70)   # degrees

WELL = SV["horn_face"] - SV["seat"] - GAP        # how deep the flange seat is sunk
HEAD_Z0 = T_Z + GAP
V = cq.Vector


# =============================================================== helpers
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cyl(r, h, origin, direction):
    return cq.Workplane(obj=cq.Solid.makeCylinder(r, h, V(*origin), V(*direction)))


def cone(r1, r2, h, origin, direction):
    return cq.Workplane(obj=cq.Solid.makeCone(r1, r2, h, V(*origin), V(*direction)))


def place(wp, origin, normal, xdir):
    """Local frame (z = outward normal) -> world."""
    return cq.Workplane(obj=wp.val().located(cq.Plane(origin=origin, xDir=xdir, normal=normal).location))


def rbox_x(x0, x1, y0, y1, z0, z1, r, front=0.0, back=0.0):
    """Box whose front silhouette has rounded corners; optional bevel on the front/back edge."""
    b = box(x0, x1, y0, y1, z0, z1).edges("|X").fillet(r)
    if front:
        b = b.faces(">X").chamfer(front)
    if back:
        b = b.faces("<X").chamfer(back)
    return b


def slope(x, y_in, y_wall, z):
    """45 degree underside for a post on a side wall, so it prints without support."""
    return (cq.Workplane("XY").polyline([(x - 0.5, y_in), (x - 0.5, y_wall), (x + abs(y_wall - y_in), y_wall), (x, y_in)]).close()
            .extrude(6.2).translate((0, 0, z - 3.1)))


def mirror_y(wp):
    return wp.mirror("XZ")


# =============================================================== servo well (shaft at origin, +z outward)
def well_block():
    c = SV["shaft_off"]
    hl, hw = SV["flange_L"] / 2 + 0.6 + TOL + 1.2, SV["W"] / 2 + 0.5 + TOL + 2.0
    return box(c - hl, c + hl, -hw, hw, -WELL - 5.0, 0)


def well_cut():
    c = SV["shaft_off"]
    fl, fw = SV["flange_L"] / 2 + 0.6 + TOL, SV["W"] / 2 + 0.5 + TOL
    w = box(c - fl, c + fl, -fw, fw, -WELL, 1)
    w = w.union(box(c - SV["L"] / 2 - 0.3 - TOL, c + SV["L"] / 2 + 0.3 + TOL, -SV["W"] / 2 - 0.4 - TOL, SV["W"] / 2 + 0.4 + TOL,
                    -WELL - 5.5, -WELL + 1))
    for s in (-1, 1):
        w = w.union(cyl(0.8, 7, (c + s * SV["screw"], 0, -WELL - 6.0), (0, 0, 1)))
    return w


def servo_body():
    """The real servo as solids, for clearance checks and renders."""
    c, z0 = SV["shaft_off"], -WELL - SV["seat"]
    s = box(c - SV["L"] / 2, c + SV["L"] / 2, -SV["W"] / 2, SV["W"] / 2, z0, z0 + SV["case_top"])
    s = s.union(box(c - SV["flange_L"] / 2, c + SV["flange_L"] / 2, -SV["W"] / 2, SV["W"] / 2, -WELL, -WELL + SV["flange_T"]))
    return s.union(cyl(5.9, SV["boss_top"] - SV["case_top"] + 1, (0, 0, z0 + SV["case_top"] - 1), (0, 0, 1)))


def horn_cut(through=40.0, open_ended=False):
    """Pocket in the driven part. Part surface z=0 faces the servo (-z); arms along x.
    Screw the horn in with 2 M2x6 through any of its holes: the thin groove grips the thread."""
    L = HORN_LEN + (30 if open_ended else 0)
    p = cq.Workplane("XY").slot2D(L, HORN_TIP + 0.5).extrude(HORN_T + 0.01)
    p = p.union(cyl(HORN_HUB / 2, HORN_T + 0.01, (0, 0, 0), (0, 0, 1)))
    for s in (-1, 1):
        p = p.union(box(min(s * 5.5, s * 13), max(s * 5.5, s * 13), -0.6, 0.6, HORN_T - 0.5, HORN_T + 4.2))
    return p.union(cyl(2.9, through, (0, 0, 0), (0, 0, 1)))


def horn1_cut(depth=4.2, through=40.0):
    """Pocket for a ONE-armed horn, arm along +x. Surface z=0 faces the servo."""
    p = cyl(HORN_HUB / 2, HORN_T + 0.01, (0, 0, 0), (0, 0, 1)).union(box(0, HORN_LEN / 2 - 2.6, -2.85, 2.85, 0, HORN_T + 0.01))
    p = p.union(cyl(2.85, HORN_T + 0.01, (HORN_LEN / 2 - 2.6, 0, 0), (0, 0, 1)))
    p = p.union(box(5.5, 13, -0.6, 0.6, HORN_T - 0.5, HORN_T + depth))
    return p.union(cyl(2.9, through, (0, 0, 0), (0, 0, 1)))


def heart(size, thick):
    """Heart outline in the YZ plane, extruded along +x."""
    pts = []
    for i in range(72):
        t = 2 * math.pi * i / 72
        pts.append((16 * math.sin(t) ** 3 * size / 32,
                    (13 * math.cos(t) - 5 * math.cos(2 * t) - 2 * math.cos(3 * t) - math.cos(4 * t)) * size / 32))
    return cq.Workplane("YZ").polyline(pts).close().extrude(thick)


SERVOS = {      # name: (origin on the part surface, outward normal, direction from shaft to body)
    "L_hip": ((0, PLATE_Y - GAP, HIP_Z), (0, 1, 0), (0, 0, -1)),
    "R_hip": ((0, -PLATE_Y + GAP, HIP_Z), (0, -1, 0), (0, 0, -1)),
    "L_shoulder": ((SHO_X, T_Y / 2, SHO_Z), (0, 1, 0), (0, 0, -1)),
    "R_shoulder": ((SHO_X, -T_Y / 2, SHO_Z), (0, -1, 0), (0, 0, -1)),
    "neck": ((NECK_X, 0, T_Z), (0, 0, 1), (-1, 0, 0)),
    "L_ankle": ((ANK_X + GAP, LEG_C, ANK_Z), (-1, 0, 0), (0, 1, 0)),
    "R_ankle": ((ANK_X + GAP, -LEG_C, ANK_Z), (-1, 0, 0), (0, -1, 0)),
}


# =============================================================== TORSO
HEART_Z, XIAO_Z0 = 33.0, 14.0
COVER_SCREWS = [(29.7, 20.5), (-29.7, 20.5), (28.5, 58.0), (-28.5, 58.0)]


# battery bay in the back cover, for cells up to 40 x 30 x 8 mm (type 803040), with 1 mm to swell
BAT_Y, BAT_TOP, BAT_LID_X, BAT_SCREW_Y, BAT_SCREW_Z = 20.5, 32.8, -14.2, 24.2, 29.0


def make_torso():
    X, Y = T_X / 2, T_Y / 2
    outer = rbox_x(-X, X, -Y, Y, 0, T_Z, 8, front=3.5, back=3.0)
    inner = rbox_x(-X + WALL, X - WALL, -Y + WALL, Y - WALL, WALL, T_Z - WALL, 6.4, front=2.8, back=1.2)
    t = outer.cut(inner)
    top5 = ("L_shoulder", "R_shoulder", "neck")
    add = None
    for n in top5:
        b = place(well_block(), *SERVOS[n])
        add = b if add is None else add.union(b)
    # everything that hangs off a wall starts from a 45 degree rib or reaches the front wall: prints clean
    add = add.union(box(18, X - 1, -8.7, 8.7, T_Z - WELL - 5, T_Z - 1))
    for s in (-1, 1):
        add = add.union(box(-12.6, X - 1, min(s * 27.0, s * (Y - 0.5)), max(s * 27.0, s * (Y - 0.5)), 1, 16))     # block that carries the hip plate
        yi, yw = s * (Y - WELL - 5), s * (Y - 1)
        xb = SHO_X + SV["W"] / 2 + 2.5 + TOL
        for zz in (26.7, 37.8, 48.9, 60.6):
            add = add.union(cq.Workplane("XY").polyline([(xb - 1, yi), (xb - 1, yw), (X - 1.5, yw), (xb, yi)]).close()
                            .extrude(1.6).translate((0, 0, zz)))
    # rails that hold the XIAO behind the heart (USB-C pointing down)
    for s in (-1, 1):
        add = add.union(box(9.5, X - 1, min(s * 9.3, s * 10.9), max(s * 9.3, s * 10.9), 1, 33))
        add = add.union(box(9.5, X - 1, min(s * 7.0, s * 10.9), max(s * 7.0, s * 10.9), XIAO_Z0 - 1.6, XIAO_Z0))
    for y, z in COVER_SCREWS:                                        # bosses, blended to the side wall
        s = 1 if y > 0 else -1
        add = add.union(cyl(3.1, 8, (SPLIT_X, y, z), (1, 0, 0)))
        add = add.union(box(SPLIT_X, SPLIT_X + 8, min(y, s * (Y - 1)), max(y, s * (Y - 1)), z - 3.1, z + 3.1))
        add = add.union(slope(SPLIT_X + 8, y - s * 3.1, s * (Y - 1), z))
    t = t.union(add.intersect(outer))
    front = t.intersect(box(SPLIT_X, 60, -60, 60, -5, 90))
    for n in top5:
        front = front.cut(place(well_cut(), *SERVOS[n]))
        c = SV["shaft_off"]                                          # room for the whole servo case, past the screw posts
        front = front.cut(place(box(c - SV["L"] / 2 - 0.3 - TOL, c + SV["L"] / 2 + 0.3 + TOL, -SV["W"] / 2 - 0.4 - TOL, SV["W"] / 2 + 0.4 + TOL,
                                    -WELL - SV["seat"] - 0.5, -WELL), *SERVOS[n]))
    front = front.cut(box(SPLIT_X - 1, BAT_LID_X + 1.5, -BAT_Y - 1.8, BAT_Y + 1.8, WALL, BAT_TOP + 1.8))     # room for the battery bay
    for y, z in COVER_SCREWS:
        front = front.cut(cyl(0.8, 7.5, (SPLIT_X - 0.5, y, z), (1, 0, 0)))
    front = front.cut(box(8.5, 21.5, -6.5, 6.5, -1, 3))              # USB-C of the XIAO, from below
    for s in (-1, 1):
        front = front.cut(box(-6, 6, min(s * 3, s * 10), max(s * 3, s * 10), -1, 3).edges("|Z").fillet(1.5))     # leg cables
        front = front.cut(box(-12.3, 12.3, min(s * PLATE_Y, s * 40), max(s * PLATE_Y, s * 40), -1, 14.3))        # seat of the hip plate
        for xx in (-8, 8):
            front = front.cut(cyl(0.8, 7.0, (xx, s * (PLATE_Y + 0.1), 9), (0, -s, 0)))
    front = front.cut(cyl(4.3, 6, (0, 14.5, T_Z - 4), (0, 0, 1)))    # head cables
    front = front.cut(heart(25, 3).translate((X - 1.0, 0, HEART_Z)))  # seat of the pink heart
    front = front.cut(cyl(4.2, 8, (X - 6, 0, HEART_Z - 2), (1, 0, 0)))
    for y, z in ((-7, 4), (7, 4), (-4.5, 6.5), (4.5, 6.5)):
        front = front.cut(cyl(0.9, 8, (X - 6, y, HEART_Z + z - 1.5), (1, 0, 0)))

    back = outer.cut(inner).intersect(box(-60, SPLIT_X, -60, 60, -5, 90))
    # lip that centres the cover inside the front shell
    lip = rbox_x(SPLIT_X - 3, SPLIT_X + 2, -Y + WALL + 0.2, Y - WALL - 0.2, WALL + 0.2, T_Z - WALL - 0.2, 6.2)
    lip = lip.cut(rbox_x(SPLIT_X - 4, SPLIT_X + 3, -Y + WALL + 1.5, Y - WALL - 1.5, WALL + 1.5, T_Z - WALL - 1.5, 5))
    lip = lip.union(box(SPLIT_X - 3, SPLIT_X, -Y + 1, Y - 1, 1, T_Z - 1).edges("|X").fillet(7).cut(
        rbox_x(SPLIT_X - 4, SPLIT_X + 3, -Y + WALL + 1.5, Y - WALL - 1.5, WALL + 1.5, T_Z - WALL - 1.5, 5)))
    for y, z in COVER_SCREWS:
        lip = lip.cut(box(SPLIT_X, SPLIT_X + 3, y - 7 if y < 0 else y - 3.5, y + 3.5 if y < 0 else y + 7, z - 3.6, z + 3.6))
    lip = lip.cut(box(SPLIT_X - 4, SPLIT_X + 3, -9.2, 9.2, T_Z - 10, T_Z - WALL))   # room for the neck well
    lip = lip.cut(box(SPLIT_X, SPLIT_X + 3, -40, 40, -1, 15))             # ... and the hip wells
    back = back.union(lip)
    for y, z in COVER_SCREWS:
        back = back.union(cyl(3.3, SPLIT_X + X, (-X, y, z), (1, 0, 0)).intersect(outer))
    for s in (-1, 1):                                                # rails for the charger board
        back = back.union(box(-X + 1, -17.0, min(s * 9.0, s * 10.5), max(s * 9.0, s * 10.5), 36, T_Z - 1))
    # battery bay: smooth walls all round, a screwed lid in front, room for the battery to swell
    xa, xf = -X + WALL, BAT_LID_X
    back = back.cut(box(xa, xf + 0.01, -BAT_Y, BAT_Y, WALL, BAT_TOP))
    back = back.union(box(-X + 1, xf, -BAT_Y - 1.4, BAT_Y + 1.4, BAT_TOP, BAT_TOP + 1.4))              # wall between battery and charger
    for s in (-1, 1):
        back = back.union(box(-X + 1, xf, min(s * BAT_Y, s * (BAT_Y + 1.4)), max(s * BAT_Y, s * (BAT_Y + 1.4)), 1, BAT_TOP + 1.4))
        back = back.union(cyl(2.7, xf + X - 1, (-X + 1, s * BAT_SCREW_Y, BAT_SCREW_Z), (1, 0, 0)))
        back = back.cut(cyl(0.8, 6.5, (xf - 6.5, s * BAT_SCREW_Y, BAT_SCREW_Z), (1, 0, 0)))
        back = back.cut(box(xf - 4.5, xf + 1, min(s * (BAT_Y - 1), s * (BAT_Y + 2)), max(s * (BAT_Y - 1), s * (BAT_Y + 2)), 18, 25))   # battery leads, either side
    back = back.cut(box(SPLIT_X, xf + 1, -BAT_Y - 3, BAT_Y + 3, 0, WALL + 0.25))      # clear of the front shell's floor
    for y in (-6.6, -2.2, 2.2, 6.6):                                 # cool air for the charger: in behind it, out at the top
        back = back.cut(box(-X - 1, xa + 0.1, y - 1.1, y + 1.1, 38, 56).edges("|X").fillet(1.0))
    for y in (11.9, 15.1, 18.3):
        for s in (-1, 1):
            back = back.cut(box(-22.0, -19.0, s * y - 1.0, s * y + 1.0, T_Z - 4, T_Z + 2))
    for y, z in COVER_SCREWS:
        back = back.cut(cyl(1.15, 30, (-40, y, z), (1, 0, 0)))
        back = back.cut(cyl(2.2, 22 - 3.0, (SPLIT_X - 3.0 - 19, y, z), (1, 0, 0)).intersect(box(-60, SPLIT_X - 3, -60, 60, 0, 90)))
    back = back.cut(box(-23.0, -16.6, -6.3, 6.3, T_Z - 4, T_Z + 2))   # USB-C charging
    back = back.cut(box(-40, -X + 5, 13.5, 21.5, 45, 49.2))           # slide switch lever
    return front.clean(), back.clean()


def make_battery_lid():
    """Plate between the battery and everything else in the torso; two M2x6."""
    x = BAT_LID_X
    p = box(x, x + 1.2, -BAT_Y - 1.2, BAT_Y + 1.2, WALL + 0.3, BAT_TOP + 1.2).edges("|X").fillet(1.5)
    for s in (-1, 1):
        p = p.union(cyl(3.0, 1.2, (x, s * BAT_SCREW_Y, BAT_SCREW_Z), (1, 0, 0)))
        p = p.union(box(x, x + 1.2, min(s * 20, s * BAT_SCREW_Y), max(s * 20, s * BAT_SCREW_Y), BAT_SCREW_Z - 3, BAT_SCREW_Z + 3))
        p = p.cut(cyl(1.15, 5, (x - 1, s * BAT_SCREW_Y, BAT_SCREW_Z), (1, 0, 0)))
    return p


# =============================================================== HEAD (own frame = world)
HZ = HEAD_Z0
OLED_Z, TOF_Z, FACE_Z = HZ + 30.5, HZ + 10.6, HZ + 25.0
HEAD_SCREWS = [(22.2, HZ + 25), (-22.2, HZ + 25)]
HFX = HEAD_CX + HEAD_X / 2             # front face x


def make_head():
    x0, x1, Y = HEAD_CX - HEAD_X / 2, HFX, HEAD_Y / 2
    w = 1.7
    outer = rbox_x(x0, x1, -Y, Y, HZ, HZ + HEAD_Z, 15, front=3.5, back=3.5)
    inner = rbox_x(x0 + w, x1 - w, -Y + w, Y - w, HZ + w, HZ + HEAD_Z - w, 13.3, front=2.9, back=2.9)
    h = outer.cut(inner)
    add = box(NECK_X - 6, NECK_X + 6, -19, 19, HZ, HZ + 6.6)
    add = add.union(cq.Workplane("XZ").polyline([(NECK_X + 5, HZ + 1), (NECK_X + 5, HZ + 6.6), (NECK_X + 6, HZ + 6.6), (NECK_X + 11.6, HZ + 1)])
                    .close().extrude(19, both=True))
    for s in (-1, 1):
        # side rails for the screen (27.3 wide) and the distance sensor (25 wide)
        add = add.union(box(x1 - 7.5, x1 - 1, min(s * 13.95, s * 15.5), max(s * 13.95, s * 15.5), OLED_Z - 12, OLED_Z + 12))
        add = add.union(box(x1 - 6.5, x1 - 1, min(s * 12.9, s * 14.4), max(s * 12.9, s * 14.4), HZ + 5.5, HZ + 15))
    for y, z in HEAD_SCREWS:
        s = 1 if y > 0 else -1
        add = add.union(cyl(3.1, 8, (HEAD_SPLIT, y, z), (1, 0, 0)))
        add = add.union(box(HEAD_SPLIT, HEAD_SPLIT + 8, min(y, s * (Y - 1)), max(y, s * (Y - 1)), z - 3.1, z + 3.1))
        add = add.union(slope(HEAD_SPLIT + 8, y - s * 3.1, s * (Y - 1), z))
    h = h.union(add.intersect(outer))
    head = h.intersect(box(HEAD_SPLIT, 90, -60, 60, 0, 200))
    head = head.cut(place(horn_cut(), (NECK_X, 0, HZ), (0, 0, 1), (0, 1, 0)))   # goes on through the top: screwdriver
    head = head.cut(cyl(10.2, 1.0, (NECK_X, 0, HZ + HEAD_Z - 0.8), (0, 0, 1)))  # seat of the pink pat button
    head = head.cut(cyl(4.3, 8, (0, 12, HZ - 1), (0, 0, 1)).intersect(box(-20, 1.4, -60, 60, 0, 200)))
    head = head.cut(cyl(4.3, 8, (-4, 12, HZ - 1), (0, 0, 1)))                    # cables
    head = head.cut(cyl(21.2, 2, (x1 - 1.0, 0, FACE_Z), (1, 0, 0)).cut(cyl(17.8, 2, (x1 - 1.0, 0, FACE_Z), (1, 0, 0))))
    head = head.cut(rbox_x(x1 - 6, x1 + 1, -12.6, 12.6, OLED_Z - 7.2, OLED_Z + 7.2, 4))   # eyes
    head = head.cut(rbox_x(x1 - 6, x1 + 1, -5.0, 5.0, TOF_Z - 2.3, TOF_Z + 2.3, 2.2))      # mouth = laser
    for y, z in HEAD_SCREWS:
        head = head.cut(cyl(0.8, 7.5, (HEAD_SPLIT - 0.5, y, z), (1, 0, 0)))
    for s in (-1, 1):
        head = head.cut(cyl(2.6, 6, (HEAD_CX, s * (Y - 4), HZ + 26), (0, s, 0)))

    cap = h.intersect(box(-60, HEAD_SPLIT, -60, 60, 0, 200))
    hole = rbox_x(HEAD_SPLIT - 4, HEAD_SPLIT + 3, -Y + w + 1.4, Y - w - 1.4, HZ + w + 1.4, HZ + HEAD_Z - w - 1.4, 12)
    lip = rbox_x(HEAD_SPLIT - 2.5, HEAD_SPLIT + 2, -Y + w + .2, Y - w - .2, HZ + w + .2, HZ + HEAD_Z - w - .2, 13.1)
    lip = lip.union(rbox_x(HEAD_SPLIT - 2.5, HEAD_SPLIT, -Y + 1, Y - 1, HZ + 1, HZ + HEAD_Z - 1, 14)).cut(hole)
    for y, z in HEAD_SCREWS:
        lip = lip.cut(box(HEAD_SPLIT, HEAD_SPLIT + 3, y - 8 if y < 0 else y - 3.5, y + 3.5 if y < 0 else y + 8, z - 3.6, z + 3.6))
    cap = cap.union(lip)
    for y, z in HEAD_SCREWS:
        cap = cap.union(cyl(3.3, HEAD_SPLIT - x0, (x0, y, z), (1, 0, 0)).intersect(outer))
        cap = cap.cut(cyl(1.15, 30, (-40, y, z), (1, 0, 0)))
        cap = cap.cut(cyl(2.2, 30, (HEAD_SPLIT - 3.0 - 30, y, z), (1, 0, 0)))
    return head.clean(), cap.clean()


def make_face_ring():
    r = cyl(21.0, 2.2, (HFX - 1.0, 0, FACE_Z), (1, 0, 0)).cut(cyl(18.0, 4, (HFX - 2.0, 0, FACE_Z), (1, 0, 0)))
    return r.faces(">X").chamfer(0.7)


def make_heart():
    h = heart(24.6, 2.4).translate((T_X / 2 - 1.0, 0, HEART_Z))
    h = h.cut(cyl(3.6, 8, (T_X / 2 - 3, 0, HEART_Z - 2), (1, 0, 0)))
    for y, z in ((-7, 4), (7, 4), (-4.5, 6.5), (4.5, 6.5)):
        h = h.cut(cyl(0.8, 8, (T_X / 2 - 3, y, HEART_Z + z - 1.5), (1, 0, 0)))
    return h


def make_pat_button():
    zt = HZ + HEAD_Z
    return cyl(10.0, 2.2, (NECK_X, 0, zt - 0.8), (0, 0, 1)).faces(">Z").edges().fillet(1.2)


def make_ear(s):
    y = s * HEAD_Y / 2
    e = cyl(8, 3.2, (HEAD_CX, y, HZ + 26), (0, s, 0)).faces(">Y" if s > 0 else "<Y").edges().fillet(1.6)
    return e.union(cyl(2.45, 4, (HEAD_CX, y - s * 2.6, HZ + 26), (0, s, 0)))


# =============================================================== ARM / LEG / FOOT
def make_arm(s=1):
    """The hands push Momoo up again after a fall: broad, flat ends, so that it tips onto its feet."""
    y0, q = T_Y / 2 + GAP, 10.5 - 4.0
    sk = (cq.Sketch().arc((0, 0), 10.5, 0.0, 360.0).arc((-q, -ARM_L + 4.0), 4.0, 0.0, 360.0).arc((q, -ARM_L + 4.0), 4.0, 0.0, 360.0).hull())
    a = cq.Workplane("XZ", origin=(SHO_X, y0, SHO_Z)).placeSketch(sk).extrude(-10.0)
    a = a.faces(">Y").edges().chamfer(1.8)
    a = a.cut(box(-20, 20, y0 + 9.2, y0 + 11, SHO_Z - 31.5, SHO_Z - 30.5))                # elbow line
    a = a.cut(box(-20, 20, y0 - 1, y0 + 2.2, SHO_Z - 80, SHO_Z - 33))                      # the hand passes a raised boot
    a = a.cut(place(horn1_cut(), (SHO_X, y0, SHO_Z), (0, 1, 0), (0, 0, -1)))
    return a if s > 0 else mirror_y(a)


def leg_side(r, z_low):
    """Side view of the leg: round top on the hip axis, straight down to z_low."""
    return cyl(r, LEG_OUT - LEG_IN, (0, LEG_IN, HIP_Z), (0, 1, 0)).intersect(box(-LEG_D, LEG_D, 0, 40, -60, 10)).union(
        box(-LEG_D, LEG_D, LEG_IN, LEG_OUT, z_low, HIP_Z))


def make_leg(s=1):
    """Thigh and shin in one. Hip servo goes in from the outside, like every other servo."""
    b = leg_side(HIP_R, LEG_BOT - 6)
    t = math.tan(math.radians(18.5))
    w = LEG_OUT - LEG_C
    under = (cq.Workplane("YZ").polyline([(LEG_C - 3, LEG_BOT), (LEG_C + 3, LEG_BOT), (LEG_C + 3 + 20, LEG_BOT + 20 * t), (LEG_C + 23, -80), (LEG_C - 23, -80),
                                          (LEG_C - 23, LEG_BOT + 20 * t)]).close().extrude(80).translate((-40, 0, 0)))
    b = b.cut(under)                                                # room to lean over the boot
    b = b.cut(cyl(40, 2, (0, LEG_IN - 1, HIP_Z), (0, 1, 0)).intersect(box(-40, 40, 0, 0.5, -90, 10)))
    b = b.edges("|Z").chamfer(1.8)
    # shin plate into the boot, with the ankle horn on its front
    p = box(ANK_X - 4.8, ANK_X, LEG_C - 9, LEG_C + 9, ANK_Z + 3, LEG_BOT + 8)
    p = p.intersect(cyl(13.2, 20, (-12, LEG_C, ANK_Z), (1, 0, 0)).union(box(-20, 20, LEG_C - 9, LEG_C + 9, ANK_Z + 9, 0)))
    p = p.union(cyl(5.7, 4.8, (ANK_X - 4.8, LEG_C, ANK_Z), (1, 0, 0))).union(box(ANK_X - 4.8, ANK_X, LEG_C - 5.7, LEG_C + 5.7, ANK_Z, ANK_Z + 6))
    b = b.union(p)
    # hip servo
    b = b.cut(place(well_cut(), *SERVOS["L_hip"]))
    c = HIP_Z - SV["shaft_off"]
    b = b.cut(box(-6.7, 6.7, PLATE_Y - GAP, LEG_OUT + 1, c - 16.7, c + 16.7))
    yb = PLATE_Y - SV["horn_face"]                                  # bottom of the servo
    b = b.cut(box(-6.5, 6.5, yb - 0.1, PLATE_Y - GAP, c - 11.7, c + 11.7))
    # cables: out of the boot, past the shin plate to the back of the leg, up, and in a groove over the hip into the torso
    b = b.cut(box(2.5, 10.2, 3.2, 7.2, LEG_BOT - 2, c - 13.0)).cut(box(-10.2, 10.2, 3.2, 7.2, LEG_BOT + 5.5, c - 13.0))
    b = b.cut(box(-10.2, -6.4, 3.2, 9.2, LEG_BOT + 5.5, HIP_Z))
    ring = cyl(HIP_R + 1, 6.0, (0, 3.2, HIP_Z), (0, 1, 0)).cut(cyl(9.6, 6.0, (0, 3.2, HIP_Z), (0, 1, 0)))
    b = b.cut(ring.intersect(box(-20, 10.5, 0, 40, HIP_Z - 0.5, 10)))
    b = b.cut(box(-6.5, 6.5, 3.2, 8.5, HIP_Z, HIP_Z + 20))             # the hip servo's own cable
    # ankle horn, arm pointing up
    b = b.cut(place(horn1_cut(2.4, 0.1), (ANK_X, LEG_C, ANK_Z), (-1, 0, 0), (0, 0, 1)))
    b = b.cut(cyl(2.6, 20, (ANK_X - 0.1, LEG_C, ANK_Z), (-1, 0, 0)))
    return b if s > 0 else mirror_y(b)


def make_leg_cap(s=1):
    """Closes the servo opening; only the round shaft housing looks through."""
    c = HIP_Z - SV["shaft_off"]
    p = box(-6.45, 6.45, LEG_OUT - 2.2, LEG_OUT - 0.1, c - 16.45, c + 16.45)
    p = p.intersect(cyl(HIP_R - 0.2, 40, (0, 0, HIP_Z), (0, 1, 0)).union(box(-20, 20, 0, 40, -60, HIP_Z)))
    p = p.cut(cyl(6.5, 20, (0, LEG_OUT - 10, HIP_Z), (0, 1, 0))).cut(box(-10, 10, 0, 40, HIP_Z - 2, 10))
    return p if s > 0 else mirror_y(p)


def make_hip_plate(s=1):
    """Pink side plate: screwed to the torso, its horn turns the leg."""
    top = box(-12, 12, PLATE_Y, PLATE_Y + 4.3, HIP_Z - 4, 14).edges("|Y and >Z").fillet(4.0)
    sk = cq.Sketch().arc((0, 0), 12.0, 0.0, 360.0).arc((0, -13.5), 9.0, 0.0, 360.0).hull()
    low = cq.Workplane("XZ", origin=(0, PLATE_Y, HIP_Z)).placeSketch(sk).extrude(-7.0).faces(">Y").edges().chamfer(2.4)
    low = low.cut(cq.Workplane("YZ").polyline([(PLATE_Y + 4.3, HIP_Z - 1.5), (PLATE_Y + 4.3, 20), (60, 20), (60, HIP_Z - 4.2), (PLATE_Y + 7.0, HIP_Z - 4.2)]).close()
                  .extrude(60).translate((-30, 0, 0)))             # slimmer where the arm hangs in front of it
    p = top.union(low)
    p = p.cut(place(horn1_cut(), (0, PLATE_Y, HIP_Z), (0, 1, 0), (0, 0, -1)))
    for xx in (-8, 8):
        p = p.cut(cyl(1.15, 20, (xx, PLATE_Y - 1, 9), (0, 1, 0))).cut(cyl(2.2, 3, (xx, PLATE_Y + 2.7, 9), (0, 1, 0)))
    return p if s > 0 else mirror_y(p)


def boot_shape(z0, z1, inset=0.0):
    b = box(BOOT_X0 + inset, BOOT_X1 - inset, LEG_C - BOOT_IN + inset, LEG_C + BOOT_OUT - inset, z0, z1)
    return b.edges("|Z and >X").fillet(11.5 - inset).edges("|Z and <X").fillet(9.0 - inset)


def make_boot(s=1):
    """Rounded boot around the ankle servo, which goes in from below."""
    b = boot_shape(SOLE_Z, ROOF_Z).faces(">Z").edges().fillet(5.0)
    b = b.cut(boot_shape(SOLE_Z - 1, ANK_Z + 2.5, 1.7)).cut(boot_shape(ANK_Z, ANK_Z + 6.4, 4.6))
    (ox, oy, oz), n, d = SERVOS["L_ankle"]
    hf, c = ox - GAP, oy + SV["shaft_off"]                         # horn face, middle of the servo
    fl = hf + SV["horn_face"] - SV["seat"]                         # seat of the flange (its rear face is 2.5 further back)
    hl, hw = SV["flange_L"] / 2, SV["L"] / 2
    # ribs that hold the servo by its ears: it slides up between them
    for y0, y1 in ((c - hl - 0.9, c - hw - 0.3), (c + hw + 0.3, LEG_C + BOOT_OUT - 1)):
        b = b.union(box(fl + 0.15, fl + 2.4, y0, y1, SOLE_Z, ROOF_Z - 1.5)).union(box(fl - 2.5 - 2.4, fl - 2.5 - 0.15, y0, y1, SOLE_Z, ROOF_Z - 1.5))
    b = b.cut(box(fl - 2.65, fl + 0.15, c - hl - 0.3, c + hl + 0.3, SOLE_Z - 1, ANK_Z + 6.4))
    b = b.cut(box(hf + 1, hf + SV["horn_face"] + 0.3, c - hw - 0.25, c + hw + 0.25, SOLE_Z - 1, ANK_Z + 6.4))
    # opening for the shin plate (leans 18 degrees each way) and the cable
    b = b.cut(box(hf - 10.2, hf + 1.2, LEG_C - 12.1, LEG_C + 13.0, SOLE_Z - 1, ROOF_Z + 1))
    b = b.cut(box(hf, hf + 7.5, LEG_C - 11.6, LEG_C - 1.0, ANK_Z - 2, ROOF_Z + 1))
    # posts for the sole screws, and the hole for the screwdriver in the heel
    for x, y in BOOT_SCREWS:
        b = b.union(cyl(2.8, 9, (x, y, SOLE_Z), (0, 0, 1)).intersect(boot_shape(SOLE_Z, ROOF_Z - 1)))
        b = b.cut(cyl(0.8, 7, (x, y, SOLE_Z - 0.5), (0, 0, 1)))
    b = b.cut(cyl(2.7, BOOT_X0 * -1, (BOOT_X0 - 5, LEG_C, ANK_Z), (1, 0, 0)))
    return b if s > 0 else mirror_y(b)


BOOT_SCREWS = [(-30.5, LEG_C - 7.5), (-30.5, LEG_C + 17.0), (34.0, LEG_C - 9.2), (3.0, LEG_C + 19.6)]


def make_sole(s=1):
    b = boot_shape(GROUND, SOLE_Z).faces("<Z").edges().chamfer(0.8)
    for x, y in BOOT_SCREWS:
        b = b.cut(cyl(1.15, 9, (x, y, GROUND - 1), (0, 0, 1))).cut(cone(2.2, 1.15, 1.3, (x, y, GROUND), (0, 0, 1)))
    return b if s > 0 else mirror_y(b)


def make_fit_test():
    b = box(-16, 28, -12, 12, -WELL - 5, 0).edges("|Z").fillet(3).cut(well_cut())
    h = box(-20, 24, 15, 29, 0, 7).edges("|Z").fillet(3).cut(horn1_cut().translate((-8, 22, 0)))
    return b.translate((0, 0, WELL + 5)).union(h.rotate((2, 22, 3.5), (3, 22, 3.5), 180)).union(box(-2, 6, 11, 16, 0, 2))


# =============================================================== electronics (for the clearance report)
def electronics():
    e = {
        "battery 40x30x8": box(-23.1, -15.1, -20, 20, 2.2, 32.2),
        "charger TP4056": box(-22.2, -17.2, -8.7, 8.7, 35.1, 63.0),
        "XIAO Sense": box(9.0, 23.0, -8.95, 8.95, XIAO_Z0, XIAO_Z0 + 21),
        "MPU-6050": box(-12.4, 8.6, 10.3, 26.5, 2.0, 5.6),
        "capacitor 1000uF": cyl(5.0, 20, (-14.5, -19.5, 36), (0, 0, 1)),
        "buzzer": cyl(6.1, 9.5, (-14.5, 17.0, 27.0 + 8.5), (0, 0, 1)),
        "OLED": box(HFX - 6.0, HFX - 2.0, -13.7, 13.7, OLED_Z - 13.9, OLED_Z + 13.9),
        "VL53L0X": box(HFX - 5.5, HFX - 2.0, -12.6, 12.6, TOF_Z - 5.35, TOF_Z + 2.6),
        "touch TTP223": box(-10, 14, -12, 12, HZ + HEAD_Z - 6.0, HZ + HEAD_Z - 2.0),
    }
    return e


# =============================================================== assemble / check / export
def build():
    tf, tb = make_torso()
    hd, cap = make_head()
    P = {}     # name: (shape, colour, body, print rotation [(axis, deg)...], copies, note)
    P["02_torso_front"] = (tf, "white", "torso", [("y", 90)], "front face down; tree supports for the two shoulder pockets")
    P["03_torso_back"] = (tb, "white", "torso", [("y", -90)], "flat back down, no supports")
    P["04_head"] = (hd, "white", "head", [("y", 90)], "face down, no supports")
    P["05_head_back"] = (cap, "white", "head", [("y", -90)], "flat back down")
    P["06_leg_left"] = (make_leg(1), "white", "L_leg", [("x", 90)], "inner side down; small support under the shin plate")
    P["07_leg_right"] = (make_leg(-1), "white", "R_leg", [("x", -90)], "inner side down; small support under the shin plate")
    P["08_boot_left"] = (make_boot(1), "pink", "L_foot", [("x", 180)], "top down")
    P["09_boot_right"] = (make_boot(-1), "pink", "R_foot", [("x", 180)], "top down")
    P["10_arm_left"] = (make_arm(1), "pink", "L_arm", [("x", 90)], "outside face down")
    P["11_arm_right"] = (make_arm(-1), "pink", "R_arm", [("x", -90)], "outside face down")
    P["12_heart"] = (make_heart(), "pink", "torso", [("y", -90)], "")
    P["13_face_ring"] = (make_face_ring(), "pink", "head", [("y", -90)], "")
    P["14_pat_button"] = (make_pat_button(), "pink", "head", [], "")
    P["15_ear_left"] = (make_ear(1), "pink", "head", [("x", -90)], "peg up")
    P["16_ear_right"] = (make_ear(-1), "pink", "head", [("x", 90)], "peg up")
    P["17_sole_left"] = (make_sole(1), "white", "L_foot", [("x", 180)], "")
    P["18_sole_right"] = (make_sole(-1), "white", "R_foot", [("x", 180)], "")
    P["19_hip_plate_left"] = (make_hip_plate(1), "pink", "torso", [("x", 90)], "flat side down")
    P["20_hip_plate_right"] = (make_hip_plate(-1), "pink", "torso", [("x", -90)], "flat side down")
    P["21_leg_cap_left"] = (make_leg_cap(1), "white", "L_leg", [("x", -90)], "")
    P["22_leg_cap_right"] = (make_leg_cap(-1), "white", "R_leg", [("x", 90)], "")
    P["25_battery_lid"] = (make_battery_lid(), "white", "torso", [("y", 90)], "PETG if you have it")
    return P


JOINTS = [   # name, parent, child, origin, axis
    ("neck_yaw", "torso", "head", (NECK_X, 0, HZ), (0, 0, 1)),
    ("L_shoulder_pitch", "torso", "L_arm", (SHO_X, T_Y / 2 + GAP, SHO_Z), (0, 1, 0)),
    ("R_shoulder_pitch", "torso", "R_arm", (SHO_X, -T_Y / 2 - GAP, SHO_Z), (0, 1, 0)),
    ("L_hip_pitch", "torso", "L_leg", (0, LEG_C, HIP_Z), (0, 1, 0)),
    ("L_ankle_roll", "L_leg", "L_foot", (0, LEG_C, ANK_Z), (1, 0, 0)),
    ("R_hip_pitch", "torso", "R_leg", (0, -LEG_C, HIP_Z), (0, 1, 0)),
    ("R_ankle_roll", "R_leg", "R_foot", (0, -LEG_C, ANK_Z), (1, 0, 0)),
]
SERVO_BODY = {"L_hip": "L_leg", "R_hip": "R_leg", "L_ankle": "L_foot", "R_ankle": "R_foot"}


def jrange(name):
    r = RANGES[name.split("_", 1)[1] if name[1] == "_" else name]
    return (-r, r) if not isinstance(r, tuple) else r


def vol(a, b):
    try:
        v = a.intersect(b)
        return sum(s.Volume() for s in v.solids().vals())
    except Exception:
        return 0.0


def check(P):
    """Every servo, board and moving part against everything it could hit. Returns a list of clashes."""
    bad = []
    servos = {n: place(servo_body(), *a) for n, a in SERVOS.items()}
    fixed = {**{f"servo {n}": s for n, s in servos.items()}, **electronics()}
    names = list(fixed)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            v = vol(fixed[a], fixed[b])
            if v > 0.05:
                bad.append(f"{a} <-> {b}: {v:.0f} mm3")
        for pn, p in P.items():
            v = vol(fixed[a], p[0])
            if v > 0.05:
                bad.append(f"{a} <-> {pn}: {v:.0f} mm3")
    pn = list(P)
    for i, a in enumerate(pn):                   # printed parts on the same body
        for b in pn[i + 1:]:
            if P[a][2] == P[b][2]:
                v = vol(P[a][0], P[b][0])
                if v > 0.05:
                    bad.append(f"{a} <-> {b}: {v:.1f} mm3")
    for j, parent, child, o, ax in JOINTS:       # sweep each joint over its range
        lo, hi = jrange(j)
        if child.endswith("arm") or child.endswith("leg"):
            angs = [lo, lo * 0.75, lo / 2, lo / 4, 0, hi / 4, hi / 2, hi * 0.75, hi]
        else:
            angs = [lo, lo / 2, 0, hi / 2, hi]
        mov = [p[0] for p in P.values() if p[2] == child] + [v for n, v in servos.items() if SERVO_BODY.get(n, "torso") == child]
        if child.endswith("leg"):                # the boot swings along
            mov += [p[0] for p in P.values() if p[2] == child[0] + "_foot"]
        sta = {n: p[0] for n, p in P.items() if p[2] in ((parent, "head") if child.endswith("arm") else (parent,))}
        sta.update({f"servo {n}": s for n, s in servos.items() if SERVO_BODY.get(n, "torso") == parent})
        for a in angs:
            for m in mov:
                mm = m.rotate(o, tuple(o[i] + ax[i] for i in range(3)), a)
                for n, s in sta.items():
                    v = vol(mm, s)
                    if v > 0.05:
                        bad.append(f"{j} at {a:.0f} deg hits {n}: {v:.0f} mm3")
    for a, b_ in ((0, 0), (-25, 25), (-50, 30)):         # legs passing each other
        L, R = ([p[0].rotate((0, 0, HIP_Z), (0, 1, HIP_Z), t) for p in P.values() if p[2] in (b + "_foot", b + "_leg")] for b, t in (("L", a), ("R", b_)))
        v = sum(vol(x, y) for x in L for y in R)
        if v > 0.05:
            bad.append(f"legs touch at {a} deg: {v:.1f} mm3")
    return bad


def write_plate(folder, parts, out, bed=(240, 240), gap=6):
    import trimesh
    meshes, x, y, row = [], 0, 0, 0
    for p in sorted(parts, key=lambda p: -p["size"][1]):
        w, d, _ = p["size"]
        if x and x + w > bed[0]:
            x, y, row = 0, y + row + gap, 0
        m = trimesh.load(os.path.join(folder, p["name"] + ".stl"))
        m.apply_translation([x + w / 2, y + d / 2, 0])
        meshes.append(m)
        x, row = x + w + gap, max(row, d)
    assert y + row <= bed[1], "plate too full"
    trimesh.util.concatenate(meshes).export(out)


def main():
    P = build()
    stl, step, mesh = (os.path.join(ROOT, d) for d in ("print/stl", "print/step", "sim/meshes"))
    for d in (stl, step, mesh):
        os.makedirs(d, exist_ok=True)
    parts, geoms = [], []
    P2 = {"01_fit_test_PRINT_FIRST": (make_fit_test(), "white", None, [], "print this first"), **P}
    total = 0
    for n, (sh, col, body, rot, note) in P2.items():
        s = sh.val()
        solids = len(sh.solids().vals())
        pr = sh
        for ax, deg in rot:
            pr = pr.rotate((0, 0, 0), {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1)}[ax], deg)
        bb = pr.val().BoundingBox()
        pr = pr.translate((-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))
        cq.exporters.export(pr, os.path.join(stl, n + ".stl"), tolerance=0.03, angularTolerance=0.15)
        cq.exporters.export(pr, os.path.join(step, n + ".step"))
        g = s.Volume() / 1000 * DENSITY * FILL
        total += g if body else 0
        parts.append(dict(name=n, colour=col, grams=round(g, 1), size=[round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)],
                          solids=solids, valid=s.isValid(), print=note))
        print(f"{n:26s} {col:5s} {g:5.1f} g  {bb.xlen:5.1f} x {bb.ylen:5.1f} x {bb.zlen:5.1f}  solids {solids}  valid {s.isValid()}")
        if body:
            cq.exporters.export(sh, os.path.join(mesh, n + ".stl"), tolerance=0.12, angularTolerance=0.3)
            geoms.append(dict(body=body, mesh=f"meshes/{n}.stl", mass_g=round(g, 2), colour=col))
    hulls = {"torso": ["02", "03", "25"], "hip_plates": ["19", "20"], "head": ["04", "05", "15", "16", "14"], "L_arm": ["10"], "R_arm": ["11"],
             "L_leg": ["06"], "R_leg": ["07"], "L_foot": ["08"], "R_foot": ["09"]}     # simple solid shapes for falling and getting up
    coll = []
    for n, ids in hulls.items():
        for grp in ([ids] if n != "hip_plates" else [[i] for i in ids]):
            v = np.vstack([trimesh.load(os.path.join(mesh, k + ".stl")).vertices for k, p in P.items() if k[:2] in grp])
            h = trimesh.convex.convex_hull(np.unique(np.round(trimesh.convex.convex_hull(v).vertices / 1.5) * 1.5, axis=0))
            m = f"hull_{n}" + ("" if n != "hip_plates" else "_" + grp[0])
            h.export(os.path.join(mesh, m + ".stl"))
            coll.append(dict(body="torso" if n == "hip_plates" else n, mesh=f"meshes/{m}.stl"))
    for n, a in SERVOS.items():
        s = place(servo_body(), *a)
        cq.exporters.export(s, os.path.join(mesh, f"servo_{n}.stl"), tolerance=0.1)
        geoms.append(dict(body=SERVO_BODY.get(n, "torso"), mesh=f"meshes/servo_{n}.stl", mass_g=13.6, colour="servo"))
    asm = cq.Assembly(name="momoo_pocket")
    for n, p in P.items():
        asm.add(p[0], name=n, color=cq.Color(*((0.95, 0.95, 0.96) if p[1] == "white" else (0.93, 0.42, 0.66))))
    asm.export(os.path.join(ROOT, "print", "momoo_pocket_assembly.step"))

    el = electronics()
    weights = {"battery 40x30x8": 20, "charger TP4056": 2.5, "XIAO Sense": 7, "MPU-6050": 2, "capacitor 1000uF": 2.5, "buzzer": 2.5,
               "OLED": 5, "VL53L0X": 1.5, "touch TTP223": 1.5}
    pm = []
    for n, s in el.items():
        c = s.val().Center()
        pm.append(dict(name=n.split()[0].replace("-", ""), body="head" if c.z > HZ else "torso", pos=[round(v, 2) for v in c.toTuple()], mass_g=weights[n]))
    pm.append(dict(name="wires", body="torso", pos=[-5, 0, 36], mass_g=14))
    pm.append(dict(name="screws", body="torso", pos=[0, 0, 15], mass_g=4))
    for col in ("white", "pink"):                                       # everything of one colour on one plate
        write_plate(stl, [p for p in parts if p["colour"] == col and "fit_test" not in p["name"]], os.path.join(ROOT, "print", f"PLATE_{col}.stl"))
    desc = dict(name="momoo_pocket", units="mm",
                servo_info=dict(model="MG90S", torque_nm=0.15, speed=8.0, note="1-cell LiPo: weaker and slower than the 4.8 V datasheet figures"),
                feedback=False, ground=GROUND, imu=[-4.5, 0, 4], stand_height=-GROUND,
                bodies={"torso": dict(parent=None, joint=None, origin=[0, 0, 0]),
                        **{c: dict(parent=p, joint=j, origin=list(o)) for j, p, c, o, _ in JOINTS}},
                joints=[dict(name=j, axis=list(ax), range=[round(math.radians(v), 4) for v in jrange(j)]) for j, _, _, _, ax in JOINTS],
                geoms=geoms, collision=coll, point_masses=pm,
                soles=[dict(body=f"{s}_foot", mesh=f"meshes/{n}.stl", center=[(BOOT_X0 + BOOT_X1) / 2, sg * (LEG_C + (BOOT_OUT - BOOT_IN) / 2), GROUND + 0.6],
                            size=[BOOT_X1 - BOOT_X0, BOOT_IN + BOOT_OUT, 1.2], r=10) for s, sg, n in (("L", 1, "17_sole_left"), ("R", -1, "18_sole_right"))])
    json.dump(desc, open(os.path.join(ROOT, "sim", "robot_description.json"), "w"), indent=1)
    json.dump(parts, open(os.path.join(ROOT, "print", "parts.json"), "w"), indent=1)
    robot = total + 7 * 13.6 + sum(p["mass_g"] for p in pm)
    print(f"\nheight {HZ + HEAD_Z + 1.4 - GROUND:.0f} mm, plastic {total:.0f} g, robot about {robot:.0f} g")
    if "--no-check" in sys.argv:
        return
    bad = check(P)
    print("clearance check:", "all clear" if not bad else f"{len(bad)} clashes")
    for b in bad:
        print("   ", b)
    sys.exit(1 if bad or any(p["solids"] != 1 or not p["valid"] for p in parts) else 0)


if __name__ == "__main__":
    main()
