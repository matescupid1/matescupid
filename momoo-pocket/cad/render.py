"""Pictures of Momoo Pocket (pip install bpy).  python render.py"""
import json, math, os, sys
import bpy
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
D = json.load(open(os.path.join(ROOT, "sim", "robot_description.json")))
SAMPLES = int(os.environ.get("SAMPLES", "48"))


def mat(name, rgb, rough=0.45, emit=0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*rgb, 1)
    b.inputs["Roughness"].default_value = rough
    if emit:
        b.inputs["Emission Color"].default_value = (*rgb, 1)
        b.inputs["Emission Strength"].default_value = emit
    return m


def reset(w, h):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"
    sc.cycles.samples, sc.cycles.use_denoising = SAMPLES, True
    sc.render.threads_mode, sc.render.threads = "FIXED", 2
    sc.render.resolution_x, sc.render.resolution_y = w, h
    sc.view_settings.view_transform = "AgX"
    wd = bpy.data.worlds.new("w"); sc.world = wd; wd.use_nodes = True
    wd.node_tree.nodes["Background"].inputs[0].default_value = (0.98, 0.9, 0.94, 1)
    wd.node_tree.nodes["Background"].inputs[1].default_value = 0.55
    M = dict(white=mat("white", (0.9, 0.9, 0.91)), pink=mat("pink", (0.87, 0.2, 0.43)), servo=mat("servo", (0.03, 0.03, 0.035)),
             eye=mat("eye", (0.55, 0.85, 1.0), emit=5), glass=mat("glass", (0.01, 0.01, 0.015), 0.1), floor=mat("floor", (0.93, 0.78, 0.85), 0.7))
    for loc, e, sz in (((300, 260, 420), 5.5e6, 260), ((300, -380, 200), 2.2e6, 300), ((-350, 100, 380), 3e6, 200)):
        l = bpy.data.lights.new("l", "AREA"); l.energy, l.size = e, sz
        o = bpy.data.objects.new("l", l); sc.collection.objects.link(o); o.location = loc
        aim(o, (0, 0, 20))
    return sc, M


def aim(o, target):
    from mathutils import Vector
    o.rotation_euler = (Vector(target) - Vector(o.location)).to_track_quat("-Z", "Y").to_euler()


def camera(sc, loc, target, lens=60):
    c = bpy.data.cameras.new("c"); c.lens, c.clip_end = lens, 5000
    o = bpy.data.objects.new("c", c); sc.collection.objects.link(o); o.location = loc
    aim(o, target); sc.camera = o


def add_robot(M, pose=None, at=(0, 0, 0), yaw=0, explode=None):
    from mathutils import Matrix, Vector
    pose, B, J = pose or {}, D["bodies"], {j["name"]: j for j in D["joints"]}

    def world(b):
        if b is None or B[b]["parent"] is None:
            return Matrix.Identity(4)
        o = Vector(B[b]["origin"]); j = J[B[b]["joint"]]
        return world(B[b]["parent"]) @ Matrix.Translation(o) @ Matrix.Rotation(pose.get(j["name"], 0), 4, Vector(j["axis"])) @ Matrix.Translation(-o)
    base = Matrix.Translation(Vector(at)) @ Matrix.Rotation(yaw, 4, "Z") @ Matrix.Translation((0, 0, -D["ground"]))
    for g in D["geoms"]:
        n = os.path.basename(g["mesh"])[:-4]
        bpy.ops.wm.stl_import(filepath=os.path.join(ROOT, "sim", g["mesh"]))
        o = bpy.context.object
        o.data.materials.append(M[g["colour"]])
        off = Vector((explode or {}).get(n, (0, 0, 0)))
        o.matrix_world = base @ Matrix.Translation(off) @ world(g["body"])
    hz = 70 + Vector((explode or {}).get("04_head", (0, 0, 0))).z
    hx = Vector((explode or {}).get("04_head", (0, 0, 0))).x
    if not explode:
        H = base @ world("head")
        bpy.ops.mesh.primitive_cube_add(size=1); s = bpy.context.object; s.data.materials.append(M["glass"])
        s.matrix_world = H @ Matrix.Translation((19.3, 0, hz + 30.5)) @ Matrix.Diagonal((1, 27, 27, 1))
        for y in (-5.4, 5.4):
            bpy.ops.mesh.primitive_uv_sphere_add(radius=1); e = bpy.context.object; e.data.materials.append(M["eye"])
            e.matrix_world = H @ Matrix.Translation((19.9, y, hz + 31)) @ Matrix.Diagonal((0.6, 3.1, 3.8, 1))
            bpy.ops.object.shade_smooth()


def floor(M):
    bpy.ops.mesh.primitive_plane_add(size=6000, location=(0, 0, 0)); bpy.context.object.data.materials.append(M["floor"])
    bpy.ops.mesh.primitive_plane_add(size=6000, location=(-900, 0, 0), rotation=(0, math.pi / 2, 0)); bpy.context.object.data.materials.append(M["floor"])


def shot(sc, name):
    sc.render.filepath = os.path.join(ROOT, "renders", name); sc.render.image_settings.file_format = "PNG"
    bpy.ops.render.render(write_still=True)


def main():
    which = sys.argv[1:] or ["hero", "exploded"]
    if "hero" in which:
        sc, M = reset(1600, 1000); floor(M)
        add_robot(M, dict(R_shoulder_pitch=-2.6, neck_yaw=0.1), at=(0, 95, 0), yaw=-0.25)
        add_robot(M, dict(L_hip_yaw=-0.35, R_hip_yaw=-0.35, L_ankle_roll=0.14, R_ankle_roll=0.14, L_shoulder_pitch=0.4, R_shoulder_pitch=-0.5), at=(20, -20, 0), yaw=0.35)
        add_robot(M, dict(neck_yaw=-0.5), at=(-10, -140, 0), yaw=2.7)
        camera(sc, (560, 30, 190), (0, -22, 82), 50); shot(sc, "momoo_pocket.png")
    if "exploded" in which:
        sc, M = reset(1400, 1400)
        ex = {"04_head": (25, 0, 55), "13_face_ring": (60, 0, 55), "14_pat_button": (25, 0, 85), "05_head_back": (-40, 0, 55), "15_ear_left": (25, 30, 55), "16_ear_right": (25, -30, 55),
              "servo_neck": (0, 0, 32), "12_heart": (55, 0, 0), "02_torso_front": (20, 0, 0), "03_torso_back": (-50, 0, 0), "25_battery_lid": (-32, 0, 0),
              "servo_L_shoulder": (20, 32, 0), "servo_R_shoulder": (20, -32, 0), "10_arm_left": (20, 62, 0), "11_arm_right": (20, -62, 0),
              "servo_L_hip": (20, 0, -42), "servo_R_hip": (20, 0, -42), "06_leg_left": (20, 22, -62), "07_leg_right": (20, -22, -62),
              "servo_L_ankle": (-22, 22, -62), "servo_R_ankle": (-22, -22, -62), "08_foot_left": (20, 22, -100), "09_foot_right": (20, -22, -100),
              "17_sole_left": (20, 22, -116), "18_sole_right": (20, -22, -116), "19_ankle_pin_left": (62, 22, -62), "20_ankle_pin_right": (62, -22, -62),
              "21_toe_cap_left": (55, 22, -100), "22_toe_cap_right": (55, -22, -100), "23_knee_pad_left": (45, 22, -62), "24_knee_pad_right": (45, -22, -62)}
        add_robot(M, explode=ex)
        camera(sc, (620, 330, 190), (0, 0, 60), 50); shot(sc, "exploded.png")


if __name__ == "__main__":
    main()
