"""
Modular bag hanger for the side of a wardrobe.

Parts
  bag_rail.stl  - French-cleat rail, screws to the wardrobe side panel.
                  Print FRONT FACE DOWN on the bed (as exported). No supports; the
                  textured plate gives the visible face a nice matte finish.
  bag_hook.stl  - Clip-on J hook. Print as many as you want.
                  Print lying on its SIDE (exactly as exported). No supports.
                  This orientation keeps the layer lines along the hook, which
                  is what makes it strong enough for heavy bags.

How it works: each hook's top lip drops over the rail's 45-degree bevel.
The weight of a bag pulls the hook down and toward the wall, so it locks in
place. Lift a hook up to move it anywhere along the rail.

Coordinates in the profile sketches: X = distance out from the wall,
Y = height. Everything below is in mm.
"""
import math
import cadquery as cq

# ============================================================
# PARAMETERS - Edit these to customize the model
# ============================================================
# --- Rail ---
rail_length = 240.0       # mm - fits a 256 mm bed (Bambu A1); any length works
rail_t = 14.0             # mm - rail thickness out from the wall
rail_back_h = 40.0        # mm - height of the rail's wall side (front is +rail_t taller)
rail_front_chamfer = 2.0  # mm - soft lower front edge

# Mounting: "hang" = no screws, two L-shaped hands rest on top of the wardrobe
#           "screw" = rail screws to the side panel
mount = "hang"

# --- Hands (mount = "hang") ---
hand_count = 2
hand_width = 30.0         # mm - hand strap width (along the rail)
hand_inset = 45.0         # mm - hand centre distance from each rail end
hand_t = 5.0              # mm - leg and arm thickness
arm_len = 120.0           # mm - how far the hand reaches across the wardrobe top
drop = 140.0              # mm - wardrobe top edge down to the top of the rail
dovetail = 2.0            # mm - dovetail undercut per side (locks leg into rail)
groove_floor = 6.0        # mm - solid rail below the leg groove (the leg rests on it)
groove_clearance = 0.3    # mm - slide fit between leg and groove
corner_r = 4.0            # mm - rounded outer corner over the wardrobe edge

# Screws (into the wardrobe side panel; only used when mount = "screw")
screw_count = 4
screw_hole_d = 4.2        # mm - clearance for 3.5-4 mm wood screws
screw_head_d = 8.5        # mm - counterbore for the screw head
screw_seat_t = 5.0        # mm - plastic left under the screw head
screw_z = 20.0            # mm - screw height on the rail
screw_end_margin = 25.0   # mm - first/last screw distance from rail ends

# --- Hook ---
hook_width = 22.0         # mm - extrusion width (print height)
fit_clearance = 0.4       # mm - gap between hook and rail surfaces
wall_gap = 0.6            # mm - gap between lip tip and wardrobe panel
back_t = 8.0              # mm - hook back plate thickness
lip_top_t = 8.0           # mm - material above the rail's top edge
arm_t = 10.0              # mm - thickness of the bag-carrying arm
arm_reach = 50.0          # mm - clear opening between back plate and hook tip
tip_t = 9.0               # mm - thickness of the upturned tip
tip_h = 38.0              # mm - tip height above hook bottom
inner_r = 12.0            # mm - inside radius of the J (gentle on straps)
outer_r = 20.0            # mm - outside radius of the J
root_r = 6.0              # mm - fillet where arm meets back plate
top_r = 3.0               # mm - rounded top front corner
edge_chamfer = 1.0        # mm - chamfer on the flat faces

# --- Preview layout ---
preview_hooks = 4         # hooks shown on the rail in the assembly preview

# ============================================================
# DERIVED
# ============================================================
rail_front_h = rail_back_h + rail_t           # bevel is 45 deg
lift = fit_clearance * math.sqrt(2)           # vertical offset for a 45-deg gap
bx0 = rail_t + fit_clearance                  # hook back plate inner face
bx1 = bx0 + back_t                            # hook back plate outer face
hook_top = rail_front_h + lip_top_t
tip_x0 = bx1 + arm_reach                      # inner face of the tip
tip_x1 = tip_x0 + tip_t


def arc_mid(cx, cy, r, ang_deg):
    a = math.radians(ang_deg)
    return (cx + r * math.cos(a), cy + r * math.sin(a))


# ============================================================
# RAIL
# ============================================================
rail_profile = [
    (0, 0),
    (rail_t - rail_front_chamfer, 0),
    (rail_t, rail_front_chamfer),
    (rail_t, rail_front_h),
    (0, rail_back_h),
]
# Sketch profile on YZ (Y = out from wall, Z = up), extrude along X.
rail = (cq.Workplane("YZ").polyline(rail_profile).close().extrude(rail_length))

# Counterbored screw holes, drilled from the front face toward the wall.
pitch = (rail_length - 2 * screw_end_margin) / max(screw_count - 1, 1)
for i in range(screw_count if mount == "screw" else 0):
    x = screw_end_margin + i * pitch
    hole = (cq.Workplane("XZ", origin=(0, rail_t + 1, 0))
            .center(x, screw_z).circle(screw_hole_d / 2).extrude(rail_t + 2))
    cbore = (cq.Workplane("XZ", origin=(0, rail_t + 1, 0))
             .center(x, screw_z).circle(screw_head_d / 2)
             .extrude(rail_t + 1 - screw_seat_t))
    rail = rail.cut(hole).cut(cbore)

# Dovetail grooves in the rail's back for the hand legs (open at the top,
# closed at the bottom so the rail sits on the leg ends).
if hand_count == 1:
    hand_xs = [rail_length / 2]
else:
    span = rail_length - 2 * hand_inset
    hand_xs = [hand_inset + span * i / (hand_count - 1) for i in range(hand_count)]
if mount == "hang":
    gc = groove_clearance
    for xc in hand_xs:
        # trapezoid in the XY plane (x along rail, y = depth), narrow at the panel
        groove = (cq.Workplane("XY", origin=(0, 0, groove_floor))
                  .polyline([(xc - hand_width / 2 + dovetail - gc, -1.0),
                             (xc + hand_width / 2 - dovetail + gc, -1.0),
                             (xc + hand_width / 2 - dovetail + gc, 0.0),
                             (xc + hand_width / 2 + gc, dovetail),        # 45 deg flank
                             (xc + hand_width / 2 + gc, hand_t + gc),
                             (xc - hand_width / 2 - gc, hand_t + gc),
                             (xc - hand_width / 2 - gc, dovetail),
                             (xc - hand_width / 2 + dovetail - gc, 0.0)])
                  .close()
                  .extrude(rail_front_h + 5))
        rail = rail.cut(groove)

# ============================================================
# HAND (L-shaped hanger; profile on XY, extruded along Z = print orientation)
#   Print X = depth (0 = wardrobe side face, negative = over the wardrobe top)
#   Print Y = height (0 = rail bottom), Print Z = width along the rail
# ============================================================
z_top = rail_front_h + drop                       # wardrobe top surface height
leg = (cq.Workplane("XY")
       .box(hand_t, z_top + hand_t - groove_floor, hand_width, centered=False)
       .translate((0, groove_floor, 0))
       .edges("|Y").edges("<X").chamfer(dovetail))          # dovetail flanks
arm = (cq.Workplane("XY")
       .box(arm_len + hand_t, hand_t, hand_width, centered=False)
       .translate((-arm_len, z_top, 0)))
hand = leg.union(arm)
hand = hand.edges(cq.selectors.NearestToPointSelector(
    (hand_t, z_top + hand_t, hand_width / 2))).fillet(corner_r)
hand = hand.edges(cq.selectors.NearestToPointSelector(
    (-arm_len, z_top + hand_t, hand_width / 2))).fillet(2.0)

# ============================================================
# HOOK (profile on XY, extruded along Z = print orientation)
# ============================================================
ic = (tip_x0 - inner_r, arm_t + inner_r)       # inner J centre
oc = (tip_x1 - outer_r, outer_r)               # outer J centre
rc = (bx1 + root_r, arm_t + root_r)            # root fillet centre
tc = (bx1 - top_r, hook_top - top_r)           # top corner centre
lip_tip_y = rail_back_h + wall_gap + lift      # lip underside at the wall gap
lip_meet_y = rail_back_h + bx0 + lift          # lip underside at the back plate

hook = (
    cq.Workplane("XY")
    .moveTo(bx0, 0)
    .lineTo(bx0, lip_meet_y)                               # back face down to bevel
    .lineTo(wall_gap, lip_tip_y)                           # lip underside (45 deg)
    .lineTo(wall_gap, lip_tip_y + 4.0)                     # lip tip
    .lineTo(bx0 - 4.0, hook_top)                           # sloped lip top
    .lineTo(tc[0], hook_top)
    .threePointArc(arc_mid(*tc, top_r, 45), (bx1, tc[1]))  # rounded top corner
    .lineTo(bx1, rc[1])
    .threePointArc(arc_mid(*rc, root_r, 225), (rc[0], arm_t))   # root fillet
    .lineTo(ic[0], arm_t)
    .threePointArc(arc_mid(*ic, inner_r, -45), (tip_x0, ic[1]))  # inner J
    .lineTo(tip_x0, tip_h)
    .threePointArc((tip_x0 + tip_t / 2, tip_h + tip_t / 2), (tip_x1, tip_h))  # round tip
    .lineTo(tip_x1, oc[1])
    .threePointArc(arc_mid(*oc, outer_r, -45), (oc[0], 0))       # outer J
    .close()
    .extrude(hook_width)
)
hook = hook.faces(">Z or <Z").edges().chamfer(edge_chamfer)

# ============================================================
# EXPORT
# ============================================================
# Rail, print orientation: wall side (Y=0) down on the bed.
rail_print = rail.rotate((0, 0, 0), (1, 0, 0), -90).translate((0, 0, 0))
rbb = rail_print.val().BoundingBox()
rail_print = rail_print.translate((0, 0, -rbb.zmin))
cq.exporters.export(rail_print, "bag_rail.stl", tolerance=0.01, angularTolerance=0.1)
cq.exporters.export(hook, "bag_hook.stl", tolerance=0.01, angularTolerance=0.1)
if mount == "hang":
    cq.exporters.export(hand, "bag_hand.stl", tolerance=0.01, angularTolerance=0.1)


def to_mounted(part):
    """Print-orientation profile part -> mounted coords, centred on x=0."""
    m = (part.rotate((0, 0, 0), (1, 0, 0), 90)      # profile XY -> XZ
             .rotate((0, 0, 0), (0, 0, 1), 90))     # out-from-wall -> +Y
    b = m.val().BoundingBox()
    return m.translate((-(b.xmin + b.xmax) / 2, 0, 0))


# Assembly preview (as mounted): X along rail, Y out from wall, Z up.
hook_mounted = to_mounted(hook)
hand_mounted = to_mounted(hand)
assembly = rail
if mount == "hang":
    for xc in hand_xs:
        assembly = assembly.union(hand_mounted.translate((xc, 0, 0)))
# Hooks go in the free spaces between/around the hands.
blocked = [(xc - hand_width / 2 - 1, xc + hand_width / 2 + 1) for xc in hand_xs] if mount == "hang" else []
slots = []
x = hook_width / 2 + 2
while x + hook_width / 2 <= rail_length - 2:
    if all(x + hook_width / 2 < a or x - hook_width / 2 > b for a, b in blocked):
        slots.append(x)
        x += hook_width + 14
    else:
        x += 2
step = max(1, len(slots) // preview_hooks)
for xc in slots[::step][:preview_hooks]:
    assembly = assembly.union(hook_mounted.translate((xc, 0, 0)))
cq.exporters.export(assembly, "bag_hanger_assembly.stl", tolerance=0.02, angularTolerance=0.15)

hb = hook.val().BoundingBox()
print(f"Rail: {rail_length} x {rail_t} x {rail_front_h} mm, mount={mount}")
print(f"Hook: {hb.xlen:.1f} out x {hb.ylen:.1f} tall x {hb.zlen:.1f} wide, opening {arm_reach} mm")
