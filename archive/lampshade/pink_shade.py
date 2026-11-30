"""
Pink fluted "ruffle" lampshade with scalloped hem + drop-in fitter ring.

Two parts:
  1. pink_shade_shell.stl  - the fluted bell shade (printed UPSIDE DOWN:
     narrow top opening flat on the bed, scalloped hem at the top of the print)
  2. pink_shade_fitter.stl - flat washer-style spider ring that sits on the
     lamp socket (like the metal ring in the original fabric shade). The shell
     has an inner ledge that rests on this ring, so no glue is needed.

Upright coordinates in the model: z=0 is the hem line, z=height is the top.

SAFETY: PLA softens around 55-60 C. Use an LED bulb only (<= 8 W).
"""
import math
import cadquery as cq

# ============================================================
# PARAMETERS - Edit these to customize the model
# ============================================================
# Overall shape (upright)
height = 150.0          # mm - hem line to top opening
r_bottom = 100.0        # mm - mean radius at the hem line
r_top = 68.0            # mm - mean radius at the top opening
bell_power = 1.6        # >1 = rounder bell curve, 1 = straight cone

# Flutes / ruffles
flute_count = 16        # number of vertical ruffles
flute_amp_bottom = 5.0  # mm - ruffle depth at the hem (scales with radius)

# Scalloped hem
scallop_drop = 14.0     # mm - how far each scallop hangs below the hem line

# Walls
wall_radial = 2.4       # mm - radial wall (~1.8 mm normal thickness on flutes)

# Fitter / ledge (shade rests on the fitter ring, fitter rests on the socket)
ledge_z = 25.0          # mm - height of ledge underside above hem line
ledge_t = 2.0           # mm - flat part of the ledge
ledge_overlap = 6.0     # mm - how far the ledge reaches over the fitter rim
fit_clearance = 0.6     # mm - radial gap between fitter rim and shell

socket_hole_d = 42.0    # mm - MEASURE: hole in the original shade's metal ring
                        #      (typ. ~42 for E27 shade-ring sockets, ~30 for E14)
fitter_t = 3.0          # mm - fitter thickness
hub_width = 9.0         # mm - ring around the socket hole
rim_width = 9.0         # mm - outer ring width
spoke_count = 4
spoke_width = 8.0       # mm

# Mesh / sampling
pts_per_section = 64
sections = 9

# ============================================================
# MODEL
# ============================================================
def mean_r(z):
    t = min(max(z / height, 0.0), 1.0)
    return r_top + (r_bottom - r_top) * (1.0 - t) ** bell_power


def section_wire(z, inset):
    R = mean_r(z)
    amp = flute_amp_bottom * R / r_bottom
    pts = []
    for i in range(pts_per_section):
        th = 2 * math.pi * i / pts_per_section
        r = R + amp * math.cos(flute_count * th) - inset
        pts.append(cq.Vector(r * math.cos(th), r * math.sin(th), z))
    return cq.Wire.assembleEdges([cq.Edge.makeSpline(pts, periodic=True)])


def fluted_solid(z0, z1, inset):
    zs = [z0 + (z1 - z0) * i / (sections - 1) for i in range(sections)]
    return cq.Solid.makeLoft([section_wire(z, inset) for z in zs], ruled=False)


z_lo = -scallop_drop - 2.0
outer = cq.Workplane().add(fluted_solid(z_lo, height, 0.0))
inner = cq.Workplane().add(fluted_solid(z_lo - 2, height + 2, wall_radial))
shell = outer.cut(inner)

# --- Scalloped hem: keep round lobes below z=0, trim the rest flat ---
big = r_bottom * 1.5
below = cq.Workplane().box(2 * big, 2 * big, scallop_drop + 10,
                           centered=(True, True, False)).translate((0, 0, -scallop_drop - 10))
lobe_w = 2 * math.pi * r_bottom / flute_count          # arc length per lobe
lobe_r = lobe_w / 2 + 0.5                              # slight overlap
for i in range(flute_count):
    th = 2 * math.pi * i / flute_count                 # centred on flute crests
    lobe = (cq.Workplane("XY")
            .cylinder(big, lobe_r, direct=(math.cos(th), math.sin(th), 0),
                      centered=(True, True, False))
            .translate((0, 0, lobe_r - scallop_drop)))
    below = below.cut(lobe)
shell = shell.cut(below)

# --- Inner ledge that rests on the fitter ring ---
r_wall_min = mean_r(ledge_z) - flute_amp_bottom * mean_r(ledge_z) / r_bottom - wall_radial
fitter_r = mean_r(0) - flute_amp_bottom - wall_radial - fit_clearance  # passes the hem
fitter_r = min(fitter_r, r_wall_min - fit_clearance)
ledge_id_r = fitter_r - ledge_overlap
r_far = r_bottom + 20
ledge_ring = (cq.Workplane("XZ")
              .polyline([(ledge_id_r, ledge_z),
                         (r_far, ledge_z),
                         (r_far, ledge_z + ledge_t + (r_far - ledge_id_r)),  # 45 deg chamfer
                         (ledge_id_r, ledge_z + ledge_t)])
              .close()
              .revolve(360, (0, 0, 0), (0, 1, 0)))
ledge = ledge_ring.intersect(cq.Workplane().add(fluted_solid(z_lo - 2, height + 2, wall_radial - 0.2)))
shell = shell.union(ledge)

# Print orientation: flip so the top opening sits flat on the bed.
shell_print = shell.rotate((0, 0, 0), (1, 0, 0), 180).translate((0, 0, height))

# --- Fitter ring (flat print) ---
hub_r_in = socket_hole_d / 2
hub_r_out = hub_r_in + hub_width
fitter = (cq.Workplane("XY").circle(fitter_r).circle(fitter_r - rim_width).extrude(fitter_t)
          .union(cq.Workplane("XY").circle(hub_r_out).circle(hub_r_in).extrude(fitter_t)))
for i in range(spoke_count):
    ang = 360.0 * i / spoke_count
    L = fitter_r - rim_width / 2 - hub_r_out + rim_width / 2
    spoke = (cq.Workplane("XY")
             .center((hub_r_out + fitter_r - rim_width) / 2, 0)
             .rect(fitter_r - rim_width - hub_r_out + 2, spoke_width)
             .extrude(fitter_t)
             .rotate((0, 0, 0), (0, 0, 1), ang))
    fitter = fitter.union(spoke)

# ============================================================
# EXPORT
# ============================================================
cq.exporters.export(shell_print, "pink_shade_shell.stl", tolerance=0.01, angularTolerance=0.1)
cq.exporters.export(shell, "preview_upright.stl", tolerance=0.05, angularTolerance=0.2)
cq.exporters.export(fitter, "pink_shade_fitter.stl", tolerance=0.01, angularTolerance=0.1)
bb = shell_print.val().BoundingBox()
print(f"Shell: {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm")
print(f"Fitter: OD {2*fitter_r:.1f} mm, socket hole {socket_hole_d} mm, ledge ID {2*ledge_id_r:.1f} mm")
