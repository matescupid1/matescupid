"""
Momoo Mini v2 - procedural robot generator.

One spec (below, or a JSON file) decides the servo type, which joints exist, the sizes and the
colours. The generator builds every printable part, fit-checks them against the servos, and
writes robot_description.json, which the simulator, the robot program and the Hub all read.
Change the spec, run this again, and everything stays in sync.

    python momoo_gen.py                    -> build/ (parts, print STLs, description, glTF)
    python momoo_gen.py my_spec.json       -> same, with your overrides

Frame: X forward, Y left, Z up, millimetres, soles at Z = 0.
"""
import copy
import json
import math
import os
import sys

import cadquery as cq

# ============================================================
# SPEC - everything about the robot that you may want to change
# ============================================================
SPEC = {
    "name": "Momoo Mini v2",
    "servo": "SCS0009",
    "legs": {
        "hip_yaw": False,          # turn the leg (better turning on the spot, +2 servos, taller)
        "ankle_roll": True,        # tilt the foot sideways (much better side balance, +2 servos)
        "spacing": 58.0,           # mm between leg centre lines (wider = more stable)
        "foot_len": 74.0, "foot_w": 44.0,
        "shin_rise": 24.0,         # ankle -> knee height (shin is two servos side by side)
        "hip_dx": -13.0, "knee_dx": 13.0,   # zig-zag leg: hip behind, knee in front of the ankle
    },
    "arms": {"enabled": True, "hand_len": 30.0},
    "torso": {"depth": 64.0, "half_width": 44.0, "height": 64.0, "corner_r": 13.0},
    "head": {"size": 54.0, "screen_d": 32.5, "screen_pcb_d": 39.5, "ears": True},
    "colours": {"main": "white", "accent": "pink"},
    "fit": 0.25, "wall": 1.8,
}

SERVOS = {
    # servo-local frame: output shaft on +Z through the origin, body towards -X (mm)
    "SCS0009": dict(
        case_x=(-17.25, 6.05), case_y=6.05, case_z=(-10.7, 10.6),
        ear_x=(-21.85, 10.65), ear_z=(6.07, 7.68), ear_holes_x=(-19.55, 8.35),
        dome_r=6.0, dome_z=(10.6, 13.7), horn_r=6.0, horn_z=(14.53, 17.73),
        torque_nm=0.22, mass_g=13.2, ticks=1024, range_deg=300.0,
        source="measured from Pollen Robotics AmazingHand scs0009.stl"),
}

JOINT_TYPES = {   # canonical axis and range (radians) for each kind of joint
    "neck_yaw": ("z", (-1.3, 1.3)), "neck_pitch": ("y", (-0.45, 0.45)),
    "shoulder_pitch": ("y", (-3.0, 3.0)), "shoulder_roll": ("x", None),
    "hip_yaw": ("z", (-0.5, 0.5)), "hip_roll": ("x", (-0.35, 0.35)), "hip_pitch": ("y", (-1.4, 1.0)),
    "knee": ("y", (-1.2, 1.2)), "ankle_pitch": ("y", (-1.0, 1.0)), "ankle_roll": ("x", (-0.4, 0.4)),
}
AXES = {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1)}


def deep_update(a, b):
    for k, v in b.items():
        if isinstance(v, dict) and isinstance(a.get(k), dict):
            deep_update(a[k], v)
        else:
            a[k] = v
    return a


# ============================================================
# GEOMETRY HELPERS
# ============================================================
def W(s):
    return cq.Workplane().add(s)


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0).translate(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))


def loc(origin, shaft, body):
    return cq.Location(cq.Plane(origin=origin, xDir=tuple(-b for b in body), normal=shaft))


def local_angle(L, gdir):
    import OCP.gp as gp
    v = gp.gp_Vec(*gdir).Transformed(L.wrapped.Transformation().Inverted())
    return math.degrees(math.atan2(v.Y(), v.X()))


class Joints:
    """Servo-specific parts: servo model, clearance, cradle, U-bracket, horn plate."""

    def __init__(self, sv, fit, wall):
        self.s, self.fit, self.wall = sv, fit, wall
        cx0, cx1 = sv["case_x"]
        cz0, cz1 = sv["case_z"]
        self.cradle_floor = cz0 - fit - wall
        self.pin_d, self.pin_len = 3.0, 3.2
        self.u_reach, self.u_t, self.u_w = 13.5, 2.4, 13.0
        self.pocket = 0.8
        self.u_top0 = sv["horn_z"][1] - self.pocket
        self.u_bot1 = self.cradle_floor - 0.5
        self.u_bot0 = self.u_bot1 - self.u_t
        self.u_span = self.u_reach + self.u_t
        self.cradle_end = -cx0 + fit + wall
        self.cw = sv["case_y"] + fit + wall        # half width of a cradle
        self.servo = self._servo()
        self.clear_path = self._clear(True)
        self.clear = self._clear(False)

    def _servo(self):
        s = self.s
        b = box(*s["case_x"], -s["case_y"], s["case_y"], *s["case_z"])
        b = b.union(box(*s["ear_x"], -s["case_y"], s["case_y"], *s["ear_z"]))
        b = b.union(cq.Workplane("XY").circle(s["dome_r"]).extrude(s["dome_z"][1] - s["dome_z"][0]).translate((0, 0, s["dome_z"][0])))
        b = b.union(cq.Workplane("XY").circle(2.0).extrude(s["horn_z"][0] - s["dome_z"][1] + 0.01).translate((0, 0, s["dome_z"][1])))
        b = b.union(cq.Workplane("XY").circle(s["horn_r"]).extrude(s["horn_z"][1] - s["horn_z"][0]).translate((0, 0, s["horn_z"][0])))
        return b

    def _clear(self, path):
        s, f = self.s, self.fit
        top = 40 if path else s["case_z"][1] + f
        g = box(s["case_x"][0] - f, s["case_x"][1] + f, -s["case_y"] - f, s["case_y"] + f, s["case_z"][0] - f, top)
        g = g.union(box(s["ear_x"][0] - f, s["ear_x"][1] + f, -s["case_y"] - f, s["case_y"] + f, s["ear_z"][0] - f, top if path else s["ear_z"][1] + f))
        reach = s["horn_z"][1] + self.u_t + 1.5 - (s["case_z"][1] - 0.5)      # horn + U arm, no further
        g = g.union(cq.Workplane("XY").circle(s["horn_r"] + 1.0).extrude(reach).translate((0, 0, s["case_z"][1] - 0.5)))
        return g

    def cradle(self):
        s, f, w = self.s, self.fit, self.wall
        x0, x1 = s["case_x"][0] - f - w, s["case_x"][1] + f + w
        y = self.cw
        c = box(x0, x1, -y, y, self.cradle_floor, s["ear_z"][0])
        c = c.union(box(s["ear_x"][0] - 1, s["ear_x"][1] + 1, -y, y, s["ear_z"][0] - 3, s["ear_z"][0]))
        c = c.cut(self.clear_path)
        for hx in s["ear_holes_x"]:
            c = c.cut(cq.Workplane("XY").center(hx, 0).circle(0.8).extrude(8).translate((0, 0, s["ear_z"][0] - 7)))
        c = c.union(cq.Workplane("XY").circle(self.pin_d / 2).extrude(-self.pin_len).translate((0, 0, self.cradle_floor + 0.01)))
        c = c.cut(box(-15, -8, -y - 1, y + 1, self.cradle_floor - 1, self.cradle_floor + 3))     # cable exit
        return c

    def u_bracket(self, base_deg):
        s = self.s

        def arm(z0, z1):
            return (cq.Workplane("XY").circle(self.u_w / 2).extrude(z1 - z0)
                    .union(cq.Workplane("XY").center(self.u_reach / 2 + 1, 0).rect(self.u_reach + 2, self.u_w).extrude(z1 - z0))
                    .translate((0, 0, z0)))
        top = arm(self.u_top0, self.u_top0 + self.u_t + self.pocket)
        top = top.cut(cq.Workplane("XY").circle(s["horn_r"] + 0.2).extrude(self.pocket + 0.01).translate((0, 0, self.u_top0 - 0.01)))
        top = top.cut(cq.Workplane("XY").circle(1.15).extrude(10).translate((0, 0, self.u_top0 - 2)))
        top = top.cut(cq.Workplane("XY").pushPoints([(4.0, 0), (-4.0, 0)]).circle(0.7).extrude(10).translate((0, 0, self.u_top0 - 2)))
        bot = arm(self.u_bot0, self.u_bot1).cut(
            cq.Workplane("XY").circle(self.pin_d / 2 + 0.2).extrude(10).translate((0, 0, self.u_bot0 - 2)))
        base = box(self.u_reach, self.u_reach + self.u_t, -self.u_w / 2, self.u_w / 2, self.u_bot0, self.u_top0 + self.u_t + self.pocket)
        return top.union(bot).union(base).rotate((0, 0, 0), (0, 0, 1), base_deg)

    def horn_plate(self, r=7.5):
        s = self.s
        z0 = s["horn_z"][1] - self.pocket
        p = cq.Workplane("XY").circle(r).extrude(self.u_t + self.pocket).translate((0, 0, z0))
        p = p.cut(cq.Workplane("XY").circle(s["horn_r"] + 0.2).extrude(self.pocket + 0.01).translate((0, 0, z0 - 0.01)))
        p = p.cut(cq.Workplane("XY").circle(1.15).extrude(10).translate((0, 0, z0 - 2)))
        return p


def heart(size, t):
    r = size * 0.28
    h = (cq.Workplane("YZ").center(-r * 0.72, r * 0.35).circle(r).extrude(t)
         .union(cq.Workplane("YZ").center(r * 0.72, r * 0.35).circle(r).extrude(t))
         .union(cq.Workplane("YZ").rect(size * 0.56, size * 0.56).extrude(t).rotate((0, 0, 0), (1, 0, 0), 45)
                .translate((0, 0, -r * 0.35))))
    return h


# ============================================================
# BUILDER
# ============================================================
class Robot:
    def __init__(self, spec):
        self.spec = spec
        self.sv = SERVOS[spec["servo"]]
        self.J = Joints(self.sv, spec["fit"], spec["wall"])
        self.parts = {}      # name -> dict(shape, body, colour)
        self.servos = {}     # joint name -> dict(loc, body)
        self.joints = []     # ordered joint table
        self.masses = []     # electronics point masses
        self.build()

    # ---------- bookkeeping
    def part(self, name, shape, body, colour="main"):
        self.parts[name] = dict(shape=shape, body=body, colour=self.spec["colours"][colour])

    def joint(self, name, kind, origin, shaft, body_dir, parent, child, servo_body, side=0):
        L = loc(origin, shaft, body_dir)
        axis_name, rng = JOINT_TYPES[kind]
        if rng is None and kind == "shoulder_roll":
            rng = (0.0, 1.6) if side > 0 else (-1.6, 0.0)
        axis = AXES[axis_name]
        direction = int(round(sum(a * b for a, b in zip(axis, shaft))))
        self.servos[name] = dict(loc=L, body=servo_body)
        self.joints.append(dict(name=name, kind=kind, parent=parent, body=child, pos=list(origin),
                                axis=list(axis), dir=direction, range=list(rng)))
        return L

    # ---------- the robot
    def build(self):
        sp, J, sv = self.spec, self.J, self.sv
        lg, ar, to, hd = sp["legs"], sp["arms"], sp["torso"], sp["head"]
        sole_t, plate_t = 2.0, 3.0

        # --- leg heights, bottom up
        ar_z = sole_t + plate_t + J.cw if lg["ankle_roll"] else None
        ap_z = (ar_z + 2 * J.u_span) if lg["ankle_roll"] else (sole_t + plate_t + J.u_span)
        kn_z = ap_z + lg["shin_rise"]
        hp_z = kn_z + J.u_span + J.cradle_end
        hr_z = hp_z + 2 * J.u_span
        hy_z = hr_z + J.cw + J.u_t - J.pocket + sv["horn_z"][1] if lg["hip_yaw"] else None
        top_leg = hy_z if lg["hip_yaw"] else hr_z
        hx, kx = lg["hip_dx"], lg["knee_dx"]
        self.torso_origin = (hx, 0.0, top_leg)

        # --- torso box
        z0 = top_leg - J.cw - 2.0 if not lg["hip_yaw"] else top_leg - 8.0
        z1 = z0 + to["height"]
        X0, X1 = hx - to["depth"] / 2 + 6, hx + to["depth"] / 2 + 6
        TY = to["half_width"]
        self.box = dict(X0=X0, X1=X1, TY=TY, z0=z0, z1=z1)
        w = 2.0
        outer = box(X0, X1, -TY, TY, z0, z1).edges("|Z").fillet(to["corner_r"]).faces("<Z or >Z").edges().fillet(5)
        inner = box(X0 + w, X1 - w, -TY + w, TY - w, z0 + w, z1 + 10).edges("|Z").fillet(to["corner_r"] - w)
        torso = outer.cut(inner)

        legs_parent = "torso"
        for side, s in (("R", -1), ("L", 1)):
            y = s * lg["spacing"] / 2
            P = f"{side}_"
            # hip yaw (optional): servo hangs in the torso floor, horn below drives the hip link
            if lg["hip_yaw"]:
                Ly = self.joint(P + "hip_yaw", "hip_yaw", (hx, y, hy_z), (0, 0, -1), (-1, 0, 0), "torso", P + "hip_link", "torso", s)
                roll_parent = P + "hip_link"
            else:
                roll_parent = "torso"
            Lr = self.joint(P + "hip_roll", "hip_roll", (hx, y, hr_z), (1, 0, 0), (0, -s, 0), roll_parent, P + "hip", roll_parent, s)
            Lp = self.joint(P + "hip_pitch", "hip_pitch", (hx, y, hp_z), (0, s, 0), (0, 0, -1), P + "hip", P + "thigh", P + "thigh", s)
            Lk = self.joint(P + "knee", "knee", (kx, y, kn_z), (0, s, 0), (0, 0, -1), P + "thigh", P + "shin", P + "shin", s)
            La = self.joint(P + "ankle_pitch", "ankle_pitch", (0, y, ap_z), (0, s, 0), (0, 0, 1), P + "shin",
                            P + ("ankle" if lg["ankle_roll"] else "foot"), P + "shin", s)
            if lg["ankle_roll"]:
                Lar = self.joint(P + "ankle_roll", "ankle_roll", (0, y, ar_z), (1, 0, 0), (0, -s, 0), P + "ankle", P + "foot", P + "foot", s)

            # hip yaw link
            if lg["hip_yaw"]:
                link = W(J.horn_plate(9).val().moved(Ly)).union(W(J.cradle().val().moved(Lr)))
                link = link.union(box(hx - 9, hx + 9, y - 9, y + 9, hr_z + J.cw - 0.5, hr_z + J.cw + 1.0))
                self.part(P + "hip_link", link.cut(W(J.clear.val().moved(Lr))), P + "hip_link")
            # hip cross
            cross = W(J.u_bracket(local_angle(Lr, (0, 0, -1))).val().moved(Lr)).union(
                W(J.u_bracket(local_angle(Lp, (0, 0, 1))).val().moved(Lp)))
            self.part(P + "hip_cross", cross, P + "hip")
            # thigh
            th = W(J.cradle().val().moved(Lp)).union(W(J.u_bracket(local_angle(Lk, (0, 0, 1))).val().moved(Lk)))
            th = th.union(box(hx - 4, kx + 4, y - 7.5, y + 7.5, kn_z + J.u_reach, hp_z - J.cradle_end + 2.5))
            self.part(P + "thigh", th.cut(W(J.clear_path.val().moved(Lp))), P + "thigh")
            # shin
            sh = W(J.cradle().val().moved(Lk)).union(W(J.cradle().val().moved(La)))
            sh = sh.union(box(-6, kx + 6, y - 7.5, y + 7.5, ap_z + 8, kn_z - 6))
            sh = sh.cut(W(J.clear_path.val().moved(Lk))).cut(W(J.clear_path.val().moved(La)))
            self.part(P + "shin", sh, P + "shin")
            # ankle cross + foot
            fy = y - s * 4.0
            fx = 4.0
            outline = (cq.Workplane("XY").rect(lg["foot_len"], lg["foot_w"]).extrude(plate_t)
                       .edges("|Z").fillet(min(14, lg["foot_w"] / 2 - 1)).translate((fx, fy, sole_t)))
            sole = (cq.Workplane("XY").rect(lg["foot_len"], lg["foot_w"]).extrude(sole_t)
                    .edges("|Z").fillet(min(14, lg["foot_w"] / 2 - 1)).translate((fx, fy, 0)))
            if lg["ankle_roll"]:
                ac = W(J.u_bracket(local_angle(La, (0, 0, -1))).val().moved(La)).union(
                    W(J.u_bracket(local_angle(Lar, (0, 0, 1))).val().moved(Lar)))
                self.part(P + "ankle_cross", ac, P + "ankle")
                foot = outline.union(W(J.cradle().val().moved(Lar))).cut(W(J.clear_path.val().moved(Lar)))
            else:
                foot = outline.union(W(J.u_bracket(local_angle(La, (0, 0, -1))).val().moved(La)))
            self.part(P + "foot", foot, P + "foot")
            self.part(P + "sole", sole, P + "foot", "accent")

            # torso: hip openings, then the servo cradles that live in the torso
            if lg["hip_yaw"]:
                torso = torso.cut(box(hx - 16, hx + 16, y - 16, y + 16, z0 - 1, z0 + 3))
                torso = torso.union(W(J.cradle().val().moved(Ly))).cut(W(J.clear.val().moved(Ly)))
            else:
                torso = torso.cut(box(hx - 19.5, hx + 22, y - 14, y + 14, z0 - 1, hr_z + 7.5))
                torso = torso.union(W(J.cradle().val().moved(Lr))).cut(W(J.clear.val().moved(Lr)))

        # --- arms
        zs = z1 - 14.0
        if ar["enabled"]:
            yc = TY - w - sv["ear_z"][1]
            for side, s in (("R", -1), ("L", 1)):
                P = f"{side}_"
                Lsp = self.joint(P + "shoulder_pitch", "shoulder_pitch", (0, s * yc, zs), (0, s, 0), (0, 0, -1),
                                 "torso", P + "upper_arm", "torso", s)
                yr = yc + sv["horn_z"][1] + J.u_t - J.pocket + 0.5 + J.cw
                Lsr = self.joint(P + "shoulder_roll", "shoulder_roll", (0, s * yr, zs), (1, 0, 0), (0, 0, 1),
                                 P + "upper_arm", P + "hand", P + "upper_arm", s)
                torso = torso.union(W(J.cradle().val().moved(Lsp))).cut(W(J.clear.val().moved(Lsp)))
                ua = W(J.horn_plate(7.5).val().moved(Lsp)).union(W(J.cradle().val().moved(Lsr)))
                y_in = s * (yc + sv["horn_z"][1] + J.u_t - J.pocket - 0.3)
                y_cr = s * (yr - J.cw + 0.3)
                ua = ua.union(box(-6, 6, min(y_in, y_cr), max(y_in, y_cr), zs - 6, zs + 8))
                self.part(P + "upper_arm", ua.cut(W(J.clear_path.val().moved(Lsr))), P + "upper_arm")
                hz = zs - J.u_span
                hand = (cq.Workplane("XY").box(16, 13, ar["hand_len"]).edges("|Y").fillet(6).edges("|X").fillet(3)
                        .translate((2, s * yr, hz - ar["hand_len"] / 2 + 1.0)))
                hand = W(J.u_bracket(local_angle(Lsr, (0, 0, -1))).val().moved(Lsr)).union(hand)
                self.part(P + "hand", hand, P + "hand", "accent")

        # --- neck yaw hangs from the lid
        nz = z1 - 2.0 - sv["ear_z"][1]
        Lny = self.joint("neck_yaw", "neck_yaw", (0, 0, nz), (0, 0, 1), (1, 0, 0), "torso", "neck", "torso")
        lid = box(X0 + w + 0.2, X1 - w - 0.2, -TY + w + 0.2, TY - w - 0.2, z1 - 2, z1).edges("|Z").fillet(to["corner_r"] - w - 0.2)
        lid = lid.union(W(J.cradle().val().moved(Lny)).intersect(box(-99, 99, -99, 99, z1 - 30, z1)))
        lid = lid.cut(W(J.clear_path.val().moved(Lny)))
        lid = lid.cut(box(X0 + 6, X0 + 16, -8, 8, z1 - 5, z1 + 1))          # cable to the head
        self.part("lid", lid, "torso")

        # --- chest: speaker grill + pink heart badge, back: switch + charge port
        hz_c = z0 + 40
        grill = [(r * math.cos(a), hz_c + r * math.sin(a)) for r, n in ((0, 1), (3.5, 6), (7, 10)) for a in [2 * math.pi * k / n for k in range(n)]]
        torso = torso.cut(cq.Workplane("YZ").pushPoints(grill).circle(1.0).extrude(10).translate((X1 - 4, 0, 0)))
        badge = heart(24, 1.6).translate((X1 + 0.01, 0, hz_c + 1))
        badge = badge.cut(cq.Workplane("YZ").pushPoints(grill).circle(1.0).extrude(10).translate((X1 - 4, 0, 0)))
        self.part("heart", badge, "torso", "accent")
        torso = torso.cut(cq.Workplane("YZ").center(-16, z0 + 22).rect(12, 7).extrude(10).translate((X0 - 3, 0, 0)))
        torso = torso.cut(cq.Workplane("YZ").center(16, z0 + 22).rect(9, 5).extrude(10).translate((X0 - 3, 0, 0)))
        # Pi Zero standoffs on the back wall (58 x 23 mm hole pattern)
        for (py, pz) in [(-29, z1 - 44), (29, z1 - 44), (-29, z1 - 21), (29, z1 - 21)]:
            torso = torso.union(cq.Workplane("YZ").center(py, pz).circle(2.6).extrude(4).translate((X0 + w - 0.2, 0, 0)))
            torso = torso.cut(cq.Workplane("YZ").center(py, pz).circle(1.1).extrude(6).translate((X0 + w - 0.5, 0, 0)))
        self.part("torso", torso, "torso")

        # --- neck + head
        plate_top = nz + sv["horn_z"][1] - J.pocket + J.u_t + J.pocket
        npz = plate_top + J.u_span + 0.5
        Lnp = self.joint("neck_pitch", "neck_pitch", (0, 0, npz), (0, 1, 0), (0, 0, 1), "neck", "head", "head")
        neck = W(J.horn_plate(8).val().moved(Lny)).union(box(-6, 6, -6, 6, plate_top - 0.5, npz - J.u_reach + 0.5))
        neck = neck.union(W(J.u_bracket(local_angle(Lnp, (0, 0, -1))).val().moved(Lnp)))
        self.part("neck", neck, "neck")
        H = hd["size"]
        hz0 = npz - 8
        hx0, hx1 = -H / 2 - 2, H / 2 - 2
        head = box(hx0, hx1, -H / 2, H / 2, hz0, hz0 + H).edges().fillet(7)
        head = head.cut(box(hx0 + 1.8, hx1 - 1.8, -H / 2 + 1.8, H / 2 - 1.8, hz0 + 1.8, hz0 + H - 1.8).edges().fillet(5.2))
        head = head.cut(box(-17, 17, -21.5, 21.5, hz0 - 1, hz0 + 3))
        fz = hz0 + H / 2
        head = head.cut(cq.Workplane("YZ").center(0, fz).circle(hd["screen_d"] / 2).extrude(10).translate((hx1 - 4, 0, 0)))
        head = head.union(cq.Workplane("YZ").center(0, fz).circle(hd["screen_pcb_d"] / 2 + 1.6).circle(hd["screen_pcb_d"] / 2)
                          .extrude(4).translate((hx1 - 1.8 - 4, 0, 0)))
        head = head.cut(cq.Workplane("XY").circle(1.0).extrude(5).translate((-2, 0, hz0 + H - 3)))
        head = head.union(W(J.cradle().val().moved(Lnp))).union(box(-8, 8, -9, 9, npz + J.cradle_end - 3, hz0 + H - 1.0))
        head = head.cut(W(J.clear_path.val().moved(Lnp)))
        cap_z = hz0 + H - 13
        self.part("head", head.intersect(box(-99, 99, -99, 99, hz0 - 5, cap_z)), "head")
        self.part("head_cap", head.intersect(box(-99, 99, -99, 99, cap_z, hz0 + H + 5)), "head")
        bezel = (cq.Workplane("YZ").center(0, fz).circle(min(hd["screen_d"] / 2 + 3.0, H / 2 - 7.5)).circle(hd["screen_d"] / 2)
                 .extrude(1.6).translate((hx1 + 0.05, 0, 0)))
        self.part("face_ring", bezel, "head", "accent")
        if hd["ears"]:
            ears = None
            for s in (-1, 1):
                e = (cq.Workplane("XZ").center(-4, hz0 + H * 0.62).circle(7).extrude(-s * 5)
                     .translate((0, s * (H / 2 + 0.05), 0)).edges().fillet(2))
                ears = e if ears is None else ears.union(e)
            self.part("ears", ears, "head", "accent")
        self.head = dict(hx1=hx1, hz0=hz0, H=H, fz=fz)

        # --- electronics (for the simulation mass model)
        self.masses = [
            ("battery_2S", 28.0, (X1 - 9, 0, z0 + 17)), ("pi_zero_2w", 11.0, (X0 + 8, 0, z1 - 32)),
            ("power_servo_adapter_amp", 25.0, (hx, 0, z0 + 40)), ("imu", 3.0, (hx, 0, z0 + 6)),
            ("speaker", 6.0, (X1 - 6, 0, hz_c)), ("screen", 8.0, (hx1 - 4, 0, fz)),
        ]
        self.imu = (hx, 0.0, z0 + 6)
        self.soles = [dict(body=f"{s}_foot", center=[4.0, sgn * (lg["spacing"] / 2 - 4.0), sole_t / 2],
                           size=[lg["foot_len"], lg["foot_w"], sole_t]) for s, sgn in (("R", -1), ("L", 1))]

    # ---------- outputs
    def description(self, mesh_dir="meshes"):
        bodies = {"torso": dict(parent=None, joint=None, origin=list(self.torso_origin))}
        for j in self.joints:
            bodies[j["body"]] = dict(parent=j["parent"], joint=j["name"], origin=j["pos"])
        geoms = []
        for n, p in self.parts.items():
            vol = p["shape"].val().Volume() / 1000
            geoms.append(dict(body=p["body"], mesh=f"{mesh_dir}/{n}.stl", mass_g=round(vol * 1.24 * 0.8, 2),
                              colour=p["colour"], collide=not n.endswith(("sole", "heart", "face_ring", "ears"))))
        for n, s in self.servos.items():
            geoms.append(dict(body=s["body"], mesh=f"{mesh_dir}/servo_{n}.stl", mass_g=self.sv["mass_g"],
                              colour="servo", collide=False))
        ids = {j["name"]: i + 1 for i, j in enumerate(self.joints)}
        return dict(
            name=self.spec["name"], spec=self.spec, servo=self.spec["servo"], servo_info=self.sv,
            bodies=bodies, joints=[dict(j, id=ids[j["name"]]) for j in self.joints], geoms=geoms,
            point_masses=[dict(name=n, mass_g=m, pos=list(p), body="torso") for n, m, p in self.masses],
            imu=list(self.imu), soles=self.soles,
        )

    def check(self):
        bad = 0
        names = list(self.parts)
        servo_solids = {n: W(self.J.servo.val().moved(s["loc"])) for n, s in self.servos.items()}
        for pn in names:
            p = self.parts[pn]["shape"]
            for sn, sv in servo_solids.items():
                i = p.intersect(sv)
                v = sum(x.Volume() for x in i.vals()) if i.vals() else 0
                if v > 0.3:
                    print(f"   OVERLAP {pn} x servo {sn}: {v:.1f} mm3")
                    bad += 1
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                a, b = self.parts[names[i]]["shape"], self.parts[names[j]]["shape"]
                ba, bb = a.val().BoundingBox(), b.val().BoundingBox()
                if ba.xmax < bb.xmin or bb.xmax < ba.xmin or ba.ymax < bb.ymin or bb.ymax < ba.ymin or ba.zmax < bb.zmin or bb.zmax < ba.zmin:
                    continue
                it = a.intersect(b)
                v = sum(x.Volume() for x in it.vals()) if it.vals() else 0
                if v > 0.5:
                    print(f"   PART OVERLAP {names[i]} x {names[j]}: {v:.1f} mm3")
                    bad += 1
        return bad, servo_solids


def main():
    spec = copy.deepcopy(SPEC)
    if len(sys.argv) > 1 and sys.argv[1].endswith(".json"):
        deep_update(spec, json.load(open(sys.argv[1])))
    out = os.environ.get("MOMOO_BUILD", "build")
    os.makedirs(f"{out}/meshes", exist_ok=True)
    r = Robot(spec)
    bad, solids = r.check()
    for n, p in r.parts.items():
        cq.exporters.export(p["shape"], f"{out}/meshes/{n}.stl", tolerance=0.03, angularTolerance=0.2)
    for n, s in solids.items():
        cq.exporters.export(s, f"{out}/meshes/servo_{n}.stl", tolerance=0.1, angularTolerance=0.3)
    desc = r.description()
    json.dump(desc, open(f"{out}/robot_description.json", "w"), indent=1)
    from cadquery.occ_impl.exporters.assembly import exportGLTF
    a = cq.Assembly(name="momoo")
    col = {"white": cq.Color(0.95, 0.95, 0.96), "pink": cq.Color(0.93, 0.42, 0.66)}
    for n, p in r.parts.items():
        a.add(p["shape"].val(), name=n, color=col.get(p["colour"], cq.Color(0.8, 0.8, 0.8)))
    for n, s in solids.items():
        a.add(s.val(), name=f"servo_{n}", color=cq.Color(0.12, 0.12, 0.13))
    exportGLTF(a, f"{out}/assembly.glb", binary=True)
    top = max(p["shape"].val().BoundingBox().zmax for p in r.parts.values())
    tot = sum(g["mass_g"] for g in desc["geoms"]) + sum(m["mass_g"] for m in desc["point_masses"])
    print(f"{spec['name']}: {len(r.joints)} servos, {len(r.parts)} printed parts, height {top:.0f} mm, mass ~{tot:.0f} g")
    print("FIT CHECK:", "OK" if bad == 0 else f"{bad} problems")


if __name__ == "__main__":
    main()
