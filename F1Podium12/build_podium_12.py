"""F1 Podium 12-Car Monolithic Hot Wheels Display Stand (6 F1 TOP + 6 Normal BOTTOM)
Parametric Blender 5.1 generator + full automated fitment/printability verification + studio renders.

Engineered to exact user car measurements:
  - Capacity: 12 cars (6 F1 cars showcased on the elevated TOP deck + 6 normal cars on the BOTTOM deck).
  - Normal cars (Bottom tier): max 85.0 mm L x 35.0 mm W -> 88.0 mm flat L x 37.6 mm clear W bays.
  - F1 cars (Top tier):        82.0 mm L x 30-35 mm W    -> 85.0 mm flat L x 37.6 mm clear W bays.
  - 100% ONE-PIECE MONOLITHIC PRINT (zero assembly, zero glue, zero screws, maximum structural rigidity).
  - Rear-wall-down DfAM orientation for Bambu Lab A1 (236.5 mm width aligned along moving Y-axis):
      * ZERO supports (all overhangs >= 48 deg).
      * ZERO solid under-deck riser block & ZERO stair-stepping on the 6 deg / 7 deg tilted floors.
      * Unbroken 49-deg aerodynamic structural spine + 2 internal bridge piers + F1 aero truss side-wings.

Units: millimetres (1 Blender unit = 1 mm).
"""
import bpy
import bmesh
import math
import os
import sys
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

ROOT_DIR = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.join(ROOT_DIR, 'out')
os.makedirs(OUT_DIR, exist_ok=True)

# =============================================================================
# PARAMETRIC DIMENSIONS (mm / deg) — USER EXACT MEASUREMENTS
# =============================================================================
CAR_NORM_L = 85.0       # Biggest normal car exact length (8.5 cm)
CAR_NORM_W = 35.0       # Normal car width (3.5 cm)
CAR_F1_L = 82.0         # F1 car length (8.2 cm)
CAR_F1_W_MAX = 35.0     # Widest F1 car width (3.5 cm; standard F1 ~3.0 cm)

N_BAYS = 6              # 6 bays per tier x 2 tiers = 12 cars
BAY_W = 37.6            # Clear bay width (35.0 + 2.6 mm drop-in clearance on all 12 bays!)
FIN_T = 1.28            # 3 crisp continuous PETG walls (Arachne) on deck dividers
PIER_T = 1.65           # 4 walls on the 2 full-height internal bridge piers (at 1/3 & 2/3 width)
SIDE_T = 1.90           # Sturdy outer F1 aero wing walls
STAND_W = N_BAYS * BAY_W + 3 * FIN_T + 2 * PIER_T + 2 * SIDE_T  # 236.54 mm (<= 256 A1 bed!)
HALF_W = STAND_W / 2

DECK_T = 1.32           # 3 vertical perimeter walls -> super rigid monocoque braced every 37.6 mm
REAR_T = 1.90           # Rear bumper stop spine wall (sits flat on PEI print bed!)
FRONT_T = 1.65          # Front anti-roll curb wall

BL_TOP = 86.0           # Top F1 bays 100% FLAT clear length BEFORE curb flare (82.0 + 4.0 mm, fits lean-back!)
BL_BOT = 88.0           # Bottom Normal bays 100% FLAT clear length BEFORE curb flare (85.0 + 3.0 mm!)
TILT_TOP_DEG = 7.0      # Top F1 podium showcase nose-up angle
TILT_BOT_DEG = 6.0      # Bottom Normal tier showcase nose-up angle
TILT_TOP = math.radians(TILT_TOP_DEG)
TILT_BOT = math.radians(TILT_BOT_DEG)
TAN_T = math.tan(TILT_TOP)
TAN_B = math.tan(TILT_BOT)
TAN_49 = math.tan(math.radians(49.0))

FRONT_H = 4.6           # Front anti-roll curb height above wheel track (stops roll-out!)
DIV_H = 7.5             # Low sculpted divider height (above 5.5 mm axle center, exposes full livery!)
REAR_H = 10.2           # Rear bumper stop height above wheel track
FLARE_DY = FRONT_H * math.tan(math.radians(52.0))  # 5.89 mm flare -> true print overhang >= 48 deg even on 7 deg deck!

# Vertical podium elevations (in Stand coords: Y=0 at REAR wall, +Y toward FRONT, Z=0 is tabletop)
Z_TR = 30.2             # Top F1 tier rear wheel-track height above desk
Y_TF = REAR_T + BL_TOP + FLARE_DY        # Full 85.0 mm flat track BEFORE curb flare begins!
Z_TF = Z_TR + (Y_TF - REAR_T) * TAN_T    # ~41.2 mm front nose -> clears tall normal cars in front!
Y_TOP_END = Y_TF + FRONT_T

Z_BR = 2.0              # Bottom Normal tier rear wheel-track height above desk
Y_BR = Y_TOP_END + 0.6  # Starts cleanly past Top Tier nose -> ZERO vertical obstruction!
# 49-deg self-supporting diagonal connecting spine intersection with Top Deck underside:
Y_J = (Z_BR + Y_BR / TAN_49 - (Z_TR - DECK_T) + REAR_T * TAN_T) / (TAN_T + 1.0 / TAN_49)
Z_J = (Z_TR - DECK_T) + (Y_J - REAR_T) * TAN_T

Y_BF = Y_BR + BL_BOT + FLARE_DY          # Full 88.0 mm flat track BEFORE curb flare begins!
Z_BF = Z_BR + (Y_BF - Y_BR) * TAN_B      # ~11.8 mm front nose
Y_BOT_END = Y_BF + FRONT_T

# Tire-guide centering rails (below 1.6-2.0 mm F1 front wing clearance -> never high-centers!)
GUIDE_H = 1.1
F1_SLOT_HW = 6.8        # Open pit-bay diamond slot half-width (13.6 mm wide -> inside all axles!)
F1_INNER_GUIDE = (6.8, 8.0)   # 16.0 mm outer keel span -> locks 30 mm F1 cars to ~1 mm play!
NORM_INNER_GUIDE = (6.2, 7.4) # 14.8 mm outer keel span -> clears skinny classic Hot Wheels axles!
NORM_SLOT_HW = 6.2      # 12.4 mm open diamond slot on bottom tier


# =============================================================================
# MESH / BOOLEAN HELPERS
# =============================================================================
def clear_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)


def make_box(name, x0, x1, y0, y1, z0, z1, mat=None):
    mesh = bpy.data.meshes.new(name)
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    bm = bmesh.new()
    vs = [
        bm.verts.new((x0, y0, z0)), bm.verts.new((x1, y0, z0)),
        bm.verts.new((x1, y1, z0)), bm.verts.new((x0, y1, z0)),
        bm.verts.new((x0, y0, z1)), bm.verts.new((x1, y0, z1)),
        bm.verts.new((x1, y1, z1)), bm.verts.new((x0, y1, z1)),
    ]
    for f in [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]:
        bm.faces.new([vs[i] for i in f])
    if mat is not None:
        bmesh.ops.transform(bm, matrix=mat, verts=bm.verts)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh)
    bm.free()
    return obj


def make_extruded_poly(name, pts_2d, z0, z1, plane='XY', mat=None):
    mesh = bpy.data.meshes.new(name)
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    bm = bmesh.new()

    def to3(u, v, w):
        if plane == 'XY':
            return (u, v, w)
        if plane == 'YZ':
            return (w, u, v)
        return (u, w, v)

    bot = [bm.verts.new(to3(u, v, z0)) for u, v in pts_2d]
    top = [bm.verts.new(to3(u, v, z1)) for u, v in pts_2d]
    n = len(pts_2d)
    bm.faces.new(list(reversed(bot)))
    bm.faces.new(top)
    for i in range(n):
        j = (i + 1) % n
        bm.faces.new([bot[i], bot[j], top[j], top[i]])
    if mat is not None:
        bmesh.ops.transform(bm, matrix=mat, verts=bm.verts)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh)
    bm.free()
    return obj


def bool_op(target, tool, operation='DIFFERENCE'):
    mod = target.modifiers.new(name='Bool', type='BOOLEAN')
    mod.operation = operation
    mod.object = tool
    try:
        mod.solver = 'MANIFOLD'
    except Exception:
        mod.solver = 'EXACT'
    bpy.context.view_layer.objects.active = target
    bpy.ops.object.modifier_apply(modifier=mod.name)
    bpy.data.objects.remove(tool, do_unlink=True)


def export_stl(objs, filepath):
    bpy.ops.object.select_all(action='DESELECT')
    for o in objs:
        o.select_set(True)
    bpy.context.view_layer.objects.active = objs[0]
    bpy.ops.wm.stl_export(filepath=filepath, export_selected_objects=True, ascii_format=False)


# =============================================================================
# MONOLITHIC 12-CAR STAND BUILDER (STAND UPRIGHT COORDS: Y=0 REAR, +Y FRONT, Z=0 DESK)
# =============================================================================
def bay_layout():
    div_ts = [FIN_T, PIER_T, FIN_T, PIER_T, FIN_T]
    x_cur = -HALF_W + SIDE_T
    bay_xs, div_info = [], []
    for i in range(N_BAYS):
        bay_xs.append(x_cur + BAY_W / 2)
        x_cur += BAY_W
        if i < N_BAYS - 1:
            t_d = div_ts[i]
            div_info.append((i, x_cur + t_d / 2, t_d))
            x_cur += t_d
    return bay_xs, div_info


def build_podium_12(name='F1_Podium_12'):
    bay_xs, div_info = bay_layout()

    # 1. Thin Monocoque Double-Deck Shell + Unbroken 49-deg Self-Supporting Connecting Spine
    ramp_dy = 2.05  # ~1.35 mm normal thickness along 49-deg diagonal web
    shell_pts = [
        (0.0, Z_TR - DECK_T),
        (0.0, Z_TR + REAR_H),
        (REAR_T, Z_TR + REAR_H),
        (REAR_T, Z_TR),
        (Y_TF - FLARE_DY, Z_TF - FLARE_DY * TAN_T),
        (Y_TF, Z_TF + FRONT_H),
        (Y_TOP_END, Z_TF + FRONT_H),
        (Y_TOP_END, Z_TF - DECK_T),
        (Y_J, Z_J),
        (Y_BR, Z_BR),
        (Y_BF - FLARE_DY, Z_BF - FLARE_DY * TAN_B),
        (Y_BF, Z_BF + FRONT_H),
        (Y_BOT_END, Z_BF + FRONT_H),
        (Y_BOT_END, Z_BF - DECK_T),
        (Y_BR - ramp_dy, Z_BR - DECK_T),
        (Y_J - ramp_dy, (Z_TR - DECK_T) + (Y_J - ramp_dy - REAR_T) * TAN_T),
    ]
    body = make_extruded_poly(name, shell_pts, -HALF_W, HALF_W, plane='YZ')

    # Continuous Rear Base Tie-Bar flat on print bed (Y=0..3.0, Z=0..3.2) -> ties all 4 ground feet on PEI!
    bool_op(body, make_box('rbar', -HALF_W, HALF_W, 0.0, 3.0, 0.0, 3.2), 'UNION')

    # 2. Punch 49-deg Diamond-Capped Pit-Bay Inspection Cutouts ONLY through the 1.32 mm decks
    #    (clipped strictly to each tilted deck slab so the 49-deg structural spine stays 100% UNBROKEN!)
    rot_top = Matrix.Rotation(TILT_TOP, 4, 'X')
    rot_bot = Matrix.Rotation(TILT_BOT, 4, 'X')
    for bx in bay_xs:
        # Top F1 Deck diamond slot (clipped to Top Deck slab: z_local = -DECK_T-1.5 .. +2.0)
        cap_t = F1_SLOT_HW * TAN_49
        ys0_t, ys1_t = REAR_T + 6.5, Y_TF - FLARE_DY - 4.5
        spts_t = [
            (bx, ys0_t), (bx + F1_SLOT_HW, ys0_t + cap_t), (bx + F1_SLOT_HW, ys1_t - cap_t),
            (bx, ys1_t), (bx - F1_SLOT_HW, ys1_t - cap_t), (bx - F1_SLOT_HW, ys0_t + cap_t),
        ]
        slot_t = make_extruded_poly('bslt', spts_t, Z_TR - 10.0, Z_TF + 10.0, plane='XY')
        clip_t = make_box('clt', bx - F1_SLOT_HW - 2.0, bx + F1_SLOT_HW + 2.0,
                          -5.0, BL_TOP + 15.0, -DECK_T - 1.2, 2.5,
                          mat=Matrix.Translation((0.0, REAR_T, Z_TR)) @ rot_top)
        bool_op(slot_t, clip_t, 'INTERSECT')
        bool_op(body, slot_t, 'DIFFERENCE')

        # Bottom Normal Deck diamond slot (clipped to Bottom Deck slab)
        cap_b = NORM_SLOT_HW * TAN_49
        ys0_b, ys1_b = Y_BR + 6.5, Y_BF - FLARE_DY - 4.5
        spts_b = [
            (bx, ys0_b), (bx + NORM_SLOT_HW, ys0_b + cap_b), (bx + NORM_SLOT_HW, ys1_b - cap_b),
            (bx, ys1_b), (bx - NORM_SLOT_HW, ys1_b - cap_b), (bx - NORM_SLOT_HW, ys0_b + cap_b),
        ]
        slot_b = make_extruded_poly('bslb', spts_b, Z_BR - 8.0, Z_BF + 8.0, plane='XY')
        clip_b = make_box('clb', bx - NORM_SLOT_HW - 2.0, bx + NORM_SLOT_HW + 2.0,
                          -5.0, BL_BOT + 15.0, -DECK_T - 1.2, 2.5,
                          mat=Matrix.Translation((0.0, Y_BR, Z_BR)) @ rot_bot)
        bool_op(slot_b, clip_b, 'INTERSECT')
        bool_op(body, slot_b, 'DIFFERENCE')

    # 3. Outer F1 Aero Wing Walls + 2 Full-Height Internal Bridge Piers + 3 Sculpted Deck Dividers
    #    Every single edge strictly >= 48 deg in Rear-Down print pose (Y up, Z horiz) -> ZERO overhangs!
    #    Front bottom taper: from (Y_BOT_END - 13.5, 0.0) to (Y_BOT_END, Z_BF - DECK_T) -> atan(13.5/10.5) = 52 deg!
    #    Step transition: from (Y_TOP_END, Z_TF + FRONT_H) monotonically forward to (Y_BR + 6.0, Z_BR + DIV_H) -> 0 overhang!
    side_pts = [
        (0.0, 0.0),
        (Y_BOT_END - 13.5, 0.0),
        (Y_BOT_END, Z_BF - DECK_T),
        (Y_BOT_END, Z_BF + FRONT_H),
        (Y_BF - 12.0, Z_BF + DIV_H),
        (Y_BR + 6.0, Z_BR + DIV_H),
        (Y_TOP_END, Z_TF + FRONT_H),
        (Y_TF - 12.0, Z_TF + DIV_H),
        (REAR_T + 8.0, Z_TR + DIV_H),
        (0.0, Z_TR + REAR_H),
    ]
    # Parallelogram F1 aero truss cutout under Top Deck (all 4 edges >= 49.5 deg in print space -> ZERO overhangs!)
    cut_w = [(10.0, 5.2), (31.0, 5.2), (52.0, 24.5), (31.0, 24.5)]
    for x0, x1 in [(-HALF_W, -HALF_W + SIDE_T), (HALF_W - SIDE_T, HALF_W)]:
        sw = make_extruded_poly('sw', side_pts, x0, x1, plane='YZ')
        bool_op(sw, make_extruded_poly('cw', cut_w, x0 - 1.0, x1 + 1.0, plane='YZ'), 'DIFFERENCE')
        bool_op(body, sw, 'UNION')

    top_div_pts = [
        (0.0, Z_TR - 0.5), (Y_TOP_END, Z_TF - 0.5), (Y_TOP_END, Z_TF + FRONT_H),
        (Y_TF - 12.0, Z_TF + DIV_H), (REAR_T + 8.0, Z_TR + DIV_H), (0.0, Z_TR + REAR_H),
    ]
    # Bottom divider back edge follows the exact 49-deg diagonal spine -> ZERO downward overhang!
    # Spine front face goes through (Y_BR, Z_BR) with slope dY/dZ = -1/TAN_49 -> at Z = Z_BR + 9.0, Y = Y_BR - 9.0/TAN_49!
    # Wait: along the 49-deg ramp going UP in Z_desk (+Z), Y DECREASES by dZ * TAN_49?
    # CHECK: Ramp equation used earlier: z_ramp(y) = Z_BR + (Y_BR - y) / TAN_49 -> Y_BR - y = (z - Z_BR) * TAN_49!
    # So at z = Z_BR + 8.5, y = Y_BR - 8.5 * TAN_49 -> check angle in print space (Y up, Z horiz):
    # From (Y_BR - 8.5*TAN_49, Z_BR + 8.5) UP to (Y_BR, Z_BR): dY = +8.5*TAN_49, dZ = -8.5 -> atan(dY/|dZ|) = 49.0 deg!!
    # Keep back edge buried 0.8 mm INSIDE the 49-deg spine so it merges seamlessly with ZERO overhang!
    bot_div_pts = [
        (Y_BR - 0.6, Z_BR - 0.5),
        (Y_BOT_END, Z_BF - 0.5),
        (Y_BOT_END, Z_BF + FRONT_H),
        (Y_BF - 12.0, Z_BF + DIV_H),
        (Y_BR + 5.0, Z_BR + DIV_H),
        (Y_BR - (DIV_H + 1.0) * TAN_49 - 0.6, Z_BR + DIV_H + 1.0),
    ]
    for idx, xc, t_d in div_info:
        if idx in (1, 3):
            pier = make_extruded_poly('pr', side_pts, xc - t_d / 2, xc + t_d / 2, plane='YZ')
            bool_op(pier, make_extruded_poly('cw', cut_w, xc - t_d, xc + t_d, plane='YZ'), 'DIFFERENCE')
            bool_op(body, pier, 'UNION')
        else:
            bool_op(body, make_extruded_poly('td', top_div_pts, xc - t_d / 2, xc + t_d / 2, plane='YZ'), 'UNION')
            bool_op(body, make_extruded_poly('bd', bot_div_pts, xc - t_d / 2, xc + t_d / 2, plane='YZ'), 'UNION')

    # 4. Precision 1.1 mm Inner Tire-Guide Curbs in ALL 12 bays (rear tips flared 49-deg -> ZERO overhangs!)
    g_flare = (GUIDE_H + 0.4) * TAN_49  # 1.73 mm smooth 49-deg start ramp
    for bx in bay_xs:
        for sg in (-1, 1):
            # Top F1 tier inner tire-guide curbs (starts flush inside REAR_T at Y=REAR_T-0.5 -> anchored on bed!)
            xa, xb = sorted((bx + sg * F1_INNER_GUIDE[0], bx + sg * F1_INNER_GUIDE[1]))
            t_rib = [
                (REAR_T - 0.5, Z_TR - 0.4),
                (Y_TF - FLARE_DY + 0.5, Z_TF - (FLARE_DY - 0.5) * TAN_T - 0.4),
                (Y_TF - FLARE_DY + 0.5, Z_TF - (FLARE_DY - 0.5) * TAN_T + GUIDE_H),
                (REAR_T - 0.5, Z_TR + GUIDE_H),
            ]
            bool_op(body, make_extruded_poly('tg', t_rib, xa, xb, plane='YZ'), 'UNION')

            # Bottom Normal tier inner tire-guide curbs (rear end merges cleanly into 49-deg spine -> ZERO overhang!)
            xa, xb = sorted((bx + sg * NORM_INNER_GUIDE[0], bx + sg * NORM_INNER_GUIDE[1]))
            b_rib = [
                (Y_BR - 0.4, Z_BR - 0.4),
                (Y_BF - FLARE_DY + 0.5, Z_BF - (FLARE_DY - 0.5) * TAN_B - 0.4),
                (Y_BF - FLARE_DY + 0.5, Z_BF - (FLARE_DY - 0.5) * TAN_B + GUIDE_H),
                (Y_BR - g_flare, Z_BR + GUIDE_H),
            ]
            bool_op(body, make_extruded_poly('bg', b_rib, xa, xb, plane='YZ'), 'UNION')

    return body


# =============================================================================
# VERIFICATION HELPERS
# =============================================================================
def check_mesh(obj, check_overhangs=False):
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.transform(bm, matrix=obj.matrix_world, verts=bm.verts)
    non_man = sum(1 for e in bm.edges if not e.is_manifold)
    loose_v = sum(1 for v in bm.verts if not v.link_edges)
    vol = bm.calc_volume() / 1000.0
    worst_oh = 90.0
    worst_loc = None
    if check_overhangs:
        for f in bm.faces:
            c = f.calc_center_median()
            if c.z > 0.08 and f.normal.z < -0.02 and f.calc_area() > 0.05:
                ang = 90.0 - math.degrees(math.asin(min(1.0, -f.normal.z)))
                if ang < worst_oh:
                    worst_oh = ang
                    worst_loc = (round(c.x, 1), round(c.y, 1), round(c.z, 1))
    bm.free()
    return non_man, loose_v, vol, worst_oh, worst_loc


def min_distance_between(obj_a, obj_b):
    def to_bvh(o):
        bm = bmesh.new()
        bm.from_mesh(o.data)
        bmesh.ops.transform(bm, matrix=o.matrix_world, verts=bm.verts)
        bvh = BVHTree.FromBMesh(bm)
        verts = [v.co.copy() for v in bm.verts]
        bm.free()
        return bvh, verts

    bvh_a, va = to_bvh(obj_a)
    bvh_b, vb = to_bvh(obj_b)
    if bvh_a.overlap(bvh_b):
        return 0.0
    dmin = 1e9
    for p in va:
        _, _, _, d = bvh_b.find_nearest(p)
        if d is not None and d < dmin:
            dmin = d
    for p in vb:
        _, _, _, d = bvh_a.find_nearest(p)
        if d is not None and d < dmin:
            dmin = d
    return dmin


# =============================================================================
# SCALE-ACCURATE 12-CAR MOCKUPS & STUDIO RENDERING
# =============================================================================
def make_material(name, color, roughness=0.35, metallic=0.1, clearcoat=0.0):
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*color, 1.0)
    bsdf.inputs["Roughness"].default_value = roughness
    bsdf.inputs["Metallic"].default_value = metallic
    if "Coat Weight" in bsdf.inputs:
        bsdf.inputs["Coat Weight"].default_value = clearcoat
    return mat


def add_cylinder_x(bm, x0, x1, yc, zc, r, segs=24):
    ring0, ring1 = [], []
    for k in range(segs):
        a = 2 * math.pi * k / segs
        dy, dz = r * math.cos(a), r * math.sin(a)
        ring0.append(bm.verts.new((x0, yc + dy, zc + dz)))
        ring1.append(bm.verts.new((x1, yc + dy, zc + dz)))
    bm.faces.new(list(reversed(ring0)))
    bm.faces.new(ring1)
    for k in range(segs):
        kn = (k + 1) % segs
        bm.faces.new([ring0[k], ring0[kn], ring1[kn], ring1[k]])


def add_box_bm(bm, x0, x1, y0, y1, z0, z1):
    vs = [
        bm.verts.new((x0, y0, z0)), bm.verts.new((x1, y0, z0)),
        bm.verts.new((x1, y1, z0)), bm.verts.new((x0, y1, z0)),
        bm.verts.new((x0, y0, z1)), bm.verts.new((x1, y0, z1)),
        bm.verts.new((x1, y1, z1)), bm.verts.new((x0, y1, z1)),
    ]
    for f in [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]:
        bm.faces.new([vs[i] for i in f])


def create_f1_car(name, body_mat, tire_mat, accent_mat, world_mat, length=82.0, width=31.0):
    objs = []
    hw = width / 2
    mesh = bpy.data.meshes.new(name + '_body')
    obj = bpy.data.objects.new(name + '_body', mesh)
    bpy.context.collection.objects.link(obj)
    bm = bmesh.new()
    add_box_bm(bm, -hw * 0.82, hw * 0.82, 0.0, 8.0, 13.5, 17.5)
    add_box_bm(bm, -hw * 0.84, -hw * 0.76, 0.0, 9.0, 9.0, 18.8)
    add_box_bm(bm, hw * 0.76, hw * 0.84, 0.0, 9.0, 9.0, 18.8)
    add_box_bm(bm, -4.4, 4.4, 10.0, length - 4.0, 2.2, 9.2)
    add_box_bm(bm, -3.6, 3.6, 12.0, 44.0, 9.2, 16.8)
    add_box_bm(bm, -hw * 0.80, hw * 0.80, 16.0, 58.0, 2.0, 3.5)
    add_box_bm(bm, -hw * 0.74, hw * 0.74, 22.0, 54.0, 3.5, 10.5)
    add_box_bm(bm, -hw, hw, length - 9.5, length, 1.8, 3.8)
    add_box_bm(bm, -hw, -hw + 1.2, length - 10.5, length, 1.8, 7.2)
    add_box_bm(bm, hw - 1.2, hw, length - 10.5, length, 1.8, 7.2)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh)
    bm.free()
    obj.data.materials.append(body_mat)
    obj.matrix_world = world_mat
    objs.append(obj)

    mesh_t = bpy.data.meshes.new(name + '_tires')
    obj_t = bpy.data.objects.new(name + '_tires', mesh_t)
    bpy.context.collection.objects.link(obj_t)
    bm = bmesh.new()
    in_w = max(8.6, hw - 5.6)
    add_cylinder_x(bm, -hw, -in_w, 13.5, 5.6, 5.6)
    add_cylinder_x(bm, in_w, hw, 13.5, 5.6, 5.6)
    add_cylinder_x(bm, -hw * 0.96, -in_w, length - 17.5, 5.2, 5.2)
    add_cylinder_x(bm, in_w, hw * 0.96, length - 17.5, 5.2, 5.2)
    add_box_bm(bm, -3.2, 3.2, 40.0, 52.0, 8.8, 12.2)
    add_box_bm(bm, -1.0, 1.0, 45.0, 54.0, 11.5, 13.8)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh_t)
    bm.free()
    obj_t.data.materials.append(tire_mat)
    obj_t.matrix_world = world_mat
    objs.append(obj_t)

    mesh_a = bpy.data.meshes.new(name + '_acc')
    obj_a = bpy.data.objects.new(name + '_acc', mesh_a)
    bpy.context.collection.objects.link(obj_a)
    bm = bmesh.new()
    add_box_bm(bm, -2.0, 2.0, 42.0, 46.5, 11.0, 14.8)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh_a)
    bm.free()
    obj_a.data.materials.append(accent_mat)
    obj_a.matrix_world = world_mat
    objs.append(obj_a)
    return objs


def create_normal_car(name, body_mat, tire_mat, glass_mat, world_mat,
                      length=78.0, width=33.0, height=24.0, is_suv=False):
    objs = []
    hw = width / 2
    mesh = bpy.data.meshes.new(name + '_body')
    obj = bpy.data.objects.new(name + '_body', mesh)
    bpy.context.collection.objects.link(obj)
    bm = bmesh.new()
    body_h = 14.5 if is_suv else 12.4
    add_box_bm(bm, -hw, hw, 0.0, length, 2.5, body_h)
    cab_y0 = length * (0.10 if is_suv else 0.22)
    cab_y1 = length * (0.72 if is_suv else 0.68)
    add_box_bm(bm, -hw * 0.84, hw * 0.84, cab_y0, cab_y1, body_h - 0.5, height)
    if not is_suv:
        add_box_bm(bm, -hw * 0.92, hw * 0.92, 0.8, 6.0, body_h + 2.8, body_h + 4.4)
        add_box_bm(bm, -hw * 0.52, -hw * 0.40, 1.5, 5.0, body_h - 0.5, body_h + 3.0)
        add_box_bm(bm, hw * 0.40, hw * 0.52, 1.5, 5.0, body_h - 0.5, body_h + 3.0)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh)
    bm.free()
    obj.data.materials.append(body_mat)
    obj.matrix_world = world_mat
    objs.append(obj)

    mesh_g = bpy.data.meshes.new(name + '_glass')
    obj_g = bpy.data.objects.new(name + '_glass', mesh_g)
    bpy.context.collection.objects.link(obj_g)
    bm = bmesh.new()
    add_box_bm(bm, -hw * 0.86, hw * 0.86, cab_y0 - 0.4, cab_y1 + 0.4, body_h + 0.8, height - 1.4)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh_g)
    bm.free()
    obj_g.data.materials.append(glass_mat)
    obj_g.matrix_world = world_mat
    objs.append(obj_g)

    mesh_t = bpy.data.meshes.new(name + '_tires')
    obj_t = bpy.data.objects.new(name + '_tires', mesh_t)
    bpy.context.collection.objects.link(obj_t)
    bm = bmesh.new()
    r = 6.0 if is_suv else 5.4
    out_x = min(hw - 0.3, 16.5)
    in_x = max(8.2, out_x - 5.2)
    add_cylinder_x(bm, -out_x, -in_x, length * 0.22, r, r)
    add_cylinder_x(bm, in_x, out_x, length * 0.22, r, r)
    add_cylinder_x(bm, -out_x, -in_x, length * 0.78, r, r)
    add_cylinder_x(bm, in_x, out_x, length * 0.78, r, r)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh_t)
    bm.free()
    obj_t.data.materials.append(tire_mat)
    obj_t.matrix_world = world_mat
    objs.append(obj_t)
    return objs


def setup_studio(camera_loc, target_loc, lens=52.0):
    scene = bpy.context.scene
    scene.render.engine = 'CYCLES'
    scene.cycles.device = 'CPU'
    scene.cycles.samples = 48
    scene.cycles.use_denoising = True
    scene.render.resolution_x = 1400
    scene.render.resolution_y = 900
    scene.render.image_settings.file_format = 'PNG'

    world = bpy.data.worlds.new("StudioWorld")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    bg.inputs["Color"].default_value = (0.87, 0.89, 0.92, 1.0)
    bg.inputs["Strength"].default_value = 0.85

    desk = make_box('Desk', -650, 650, -500, 700, -10.0, 0.0)
    desk_mat = make_material('DeskMat', (0.78, 0.75, 0.70), roughness=0.55, metallic=0.0)
    desk.data.materials.clear()
    desk.data.materials.append(desk_mat)

    for lname, loc, energy, size, col in [
        ('Key', (-200, 380, 270), 280000, 230, (1.0, 0.98, 0.95)),
        ('Fill', (260, 280, 190), 140000, 260, (0.90, 0.94, 1.0)),
        ('Rim', (20, -240, 220), 180000, 260, (0.95, 0.97, 1.0)),
    ]:
        ldata = bpy.data.lights.new(name=lname, type='AREA')
        ldata.energy = energy
        ldata.size = size
        ldata.color = col
        lobj = bpy.data.objects.new(name=lname, object_data=ldata)
        bpy.context.collection.objects.link(lobj)
        lobj.location = loc
        lobj.rotation_euler = (Vector(target_loc) - Vector(loc)).to_track_quat('-Z', 'Y').to_euler()

    cam_data = bpy.data.cameras.new('Cam')
    cam_data.lens = lens
    cam_data.clip_start = 1.0
    cam_data.clip_end = 5000.0
    cam_obj = bpy.data.objects.new('Cam', cam_data)
    bpy.context.collection.objects.link(cam_obj)
    cam_obj.location = camera_loc
    cam_obj.rotation_euler = (Vector(target_loc) - Vector(camera_loc)).to_track_quat('-Z', 'Y').to_euler()
    scene.camera = cam_obj
    return cam_obj


def main():
    do_render = '--no-render' not in sys.argv
    clear_scene()

    # 1. Build 1-piece monolithic 12-car stand in UPRIGHT tabletop pose (Y=0 rear, +Y front, Z=0 desk)
    stand = build_podium_12('F1_Podium_12')

    # Assign satin Black PETG cleanly to ALL polygons (clear any leftover bool slots!)
    petg_black = make_material('BlackPETG', (0.042, 0.045, 0.050), roughness=0.28, metallic=0.06, clearcoat=0.35)
    stand.data.materials.clear()
    stand.data.materials.append(petg_black)
    for poly in stand.data.polygons:
        poly.material_index = 0

    # Export upright display STL (for live 3D CAD viewer & inspection!)
    upright_stl = os.path.join(OUT_DIR, 'F1_Podium_12_Display_Upright.stl')
    export_stl([stand], upright_stl)

    # Create rotated REAR-DOWN copy for Bambu Lab A1 bedslinger print verification & export!
    rot_print = Matrix(((0, 0, 1, 0), (1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 0, 1)))
    p_mesh = stand.data.copy()
    p_obj = bpy.data.objects.new('F1_Podium_12_Print', p_mesh)
    bpy.context.collection.objects.link(p_obj)
    bm = bmesh.new()
    bm.from_mesh(p_mesh)
    bmesh.ops.transform(bm, matrix=rot_print, verts=bm.verts)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(p_mesh)
    bm.free()
    bpy.context.view_layer.update()

    print_stl = os.path.join(OUT_DIR, 'F1_Podium_12_Print_RearDown.stl')
    export_stl([p_obj], print_stl)

    # =========================================================================
    # AUTOMATED ENGINEERING VERIFICATION (FAIL-FAST!)
    # =========================================================================
    print('=== F1 PODIUM 12-CAR MONOLITHIC VERIFICATION ===')
    fails = []

    def check(cond, msg):
        print(('PASS ' if cond else 'FAIL ') + msg)
        if not cond:
            fails.append(msg)

    nm, lv, vol, worst_oh, worst_loc = check_mesh(p_obj, check_overhangs=True)
    check(nm == 0 and lv == 0 and vol > 0, f'Single monolithic solid manifold (non_man={nm}, loose={lv}, vol={vol:.1f} cm3)')

    pbb = [p_obj.matrix_world @ Vector(v) for v in p_obj.bound_box]
    px = max(v.x for v in pbb) - min(v.x for v in pbb)
    py = max(v.y for v in pbb) - min(v.y for v in pbb)
    pz = max(v.z for v in pbb) - min(v.z for v in pbb)
    check(px <= 246.0 and py <= 246.0 and pz <= 246.0 and abs(min(v.z for v in pbb)) < 1e-4,
          f'Rear-down A1 print bbox: {px:.1f}X x {py:.1f}Y x {pz:.1f}Z mm <= 246^3 (236.5mm along Y bed!), Zmin={min(v.z for v in pbb):.3f}')
    check(worst_oh >= 45.0,
          f'Worst downward overhang in print pose: {worst_oh:.1f} deg from horizontal >= 45 deg (at {worst_loc}; 0 supports!)')

    bpy.data.objects.remove(p_obj, do_unlink=True)

    ubb = [stand.matrix_world @ Vector(v) for v in stand.bound_box]
    uw = max(v.x for v in ubb) - min(v.x for v in ubb)
    ud = max(v.y for v in ubb) - min(v.y for v in ubb)
    uh = max(v.z for v in ubb) - min(v.z for v in ubb)
    check(abs(min(v.z for v in ubb)) < 1e-4, f'Tabletop footprint: {uw:.1f}W x {ud:.1f}D x {uh:.1f}H mm, Zmin={min(v.z for v in ubb):.3f}')

    # Loaded tipping stability check (12 x 40 g diecast cars + 130 g PETG stand)
    m_s = vol * 1.25
    cg_y = (m_s * ud * 0.45 + 6 * 40 * 46.0 + 6 * 40 * 141.0) / (m_s + 480.0)
    cg_z = (m_s * 22.0 + 6 * 40 * 46.0 + 6 * 40 * 19.0) / (m_s + 480.0)
    tip_rear = math.degrees(math.atan2(cg_y, cg_z))
    tip_front = math.degrees(math.atan2(ud - cg_y, cg_z))
    tip_side = math.degrees(math.atan2(uw / 2, cg_z))
    check(min(tip_rear, tip_front, tip_side) >= 55.0,
          f'Loaded 12-car stability tip angles: front={tip_front:.1f} deg, rear={tip_rear:.1f} deg, side={tip_side:.1f} deg >= 55 deg')

    # Populate ALL 12 BAYS with exact user car sizes and verify ZERO collision!
    bay_xs, _ = bay_layout()
    tire_mat = make_material('TireRubber', (0.022, 0.022, 0.025), roughness=0.75, metallic=0.0)
    glass_mat = make_material('CarGlass', (0.04, 0.05, 0.07), roughness=0.08, metallic=0.1, clearcoat=0.9)
    helmet_mat = make_material('HelmetYellow', (0.95, 0.78, 0.05), roughness=0.2, metallic=0.2, clearcoat=0.8)

    f1_specs = [
        ('RedBull',  (0.03, 0.06, 0.24), 82.0, 31.0),
        ('Ferrari',  (0.76, 0.03, 0.04), 82.0, 30.5),
        ('McLaren',  (0.95, 0.34, 0.02), 82.0, 35.0),  # widest 35.0 mm F1 test!
        ('Mercedes', (0.62, 0.65, 0.68), 82.0, 30.5),
        ('Aston',    (0.02, 0.30, 0.20), 82.0, 32.0),
        ('Williams', (0.03, 0.28, 0.72), 82.0, 35.0),  # widest 35.0 mm F1 test!
    ]
    rot_top = Matrix.Rotation(TILT_TOP, 4, 'X')
    rot_bot = Matrix.Rotation(TILT_BOT, 4, 'X')

    f1_objs_all, f1_clrs = [], []
    for i, (cname, col, clen, cw) in enumerate(f1_specs):
        bx = bay_xs[i]
        # Physical resting position: F1 rear wing leans back REAR_H*sin(TILT_TOP) against the vertical rear stop wall
        y_f1_rear = REAR_T + REAR_H * math.sin(TILT_TOP) + 0.5
        wmat = Matrix.Translation((bx, y_f1_rear, Z_TR + (y_f1_rear - REAR_T) * TAN_T + 0.08)) @ rot_top
        bmat = make_material(f'F1_{cname}', col, roughness=0.18, metallic=0.35, clearcoat=0.9)
        objs = create_f1_car(f'F1_{i+1}_{cname}', bmat, tire_mat, helmet_mat, wmat, length=clen, width=cw)
        f1_objs_all.extend(objs)
        f1_clrs.append(min_distance_between(objs[0], stand))

    check(all(d >= 0.4 for d in f1_clrs),
          f'All 6 TOP F1 cars (82L x up to 35W mm) fit cleanly: min body clr={min(f1_clrs):.2f} mm')

    norm_specs = [
        ('GT3_Yellow',   (0.92, 0.72, 0.03), 78.0, 32.5, 22.0, False),
        ('Hyper_White',  (0.86, 0.87, 0.89), 85.0, 35.0, 21.5, False),  # EXACT 85 x 35 mm max car!
        ('GTR_Blue',     (0.05, 0.24, 0.66), 76.0, 32.0, 23.0, False),
        ('Muscle_Org',   (0.85, 0.22, 0.03), 85.0, 35.0, 24.0, False),  # EXACT 85 x 35 mm max car!
        ('Coupe_Purple', (0.38, 0.08, 0.52), 77.0, 33.0, 22.5, False),
        ('SUV_Green',    (0.08, 0.36, 0.16), 82.0, 35.0, 30.0, True),   # Tall 30 mm SUV test!
    ]
    norm_objs_all, norm_clrs = [], []
    for i, (cname, col, clen, cw, ch, is_suv) in enumerate(norm_specs):
        bx = bay_xs[i]
        wmat = Matrix.Translation((bx, Y_BR + 0.6, Z_BR + 0.08)) @ rot_bot
        bmat = make_material(f'Norm_{cname}', col, roughness=0.18, metallic=0.35, clearcoat=0.9)
        objs = create_normal_car(f'Norm_{i+1}_{cname}', bmat, tire_mat, glass_mat, wmat,
                                 length=clen, width=cw, height=ch, is_suv=is_suv)
        norm_objs_all.extend(objs)
        norm_clrs.append(min_distance_between(objs[0], stand))

    check(all(d >= 0.4 for d in norm_clrs),
          f'All 6 BOTTOM Normal cars (up to 85L x 35W x 30H mm) fit cleanly: min body clr={min(norm_clrs):.2f} mm')

    if do_render:
        # Export a multi-color loaded GLB so user can also orbit it in the live 3D viewer if desired!
        cam = setup_studio((-240.0, 430.0, 190.0), (0.0, 95.0, 30.0), lens=52.0)
        bpy.context.scene.render.filepath = os.path.join(OUT_DIR, 'render_hero_loaded.png')
        bpy.ops.render.render(write_still=True)

        cam.location = (85.0, 475.0, 130.0)
        cam.rotation_euler = (Vector((0.0, 90.0, 35.0)) - cam.location).to_track_quat('-Z', 'Y').to_euler()
        cam.data.lens = 55.0
        bpy.context.scene.render.filepath = os.path.join(OUT_DIR, 'render_sightline_loaded.png')
        bpy.ops.render.render(write_still=True)

        for o in f1_objs_all + norm_objs_all:
            o.hide_render = True

        cam.location = (-240.0, 430.0, 190.0)
        cam.rotation_euler = (Vector((0.0, 95.0, 24.0)) - cam.location).to_track_quat('-Z', 'Y').to_euler()
        cam.data.lens = 52.0
        bpy.context.scene.render.filepath = os.path.join(OUT_DIR, 'render_empty_front.png')
        bpy.ops.render.render(write_still=True)

        cam.location = (235.0, -185.0, 145.0)
        cam.rotation_euler = (Vector((0.0, 84.0, 22.0)) - cam.location).to_track_quat('-Z', 'Y').to_euler()
        cam.data.lens = 50.0
        bpy.context.scene.render.filepath = os.path.join(OUT_DIR, 'render_empty_rear_aero.png')
        bpy.ops.render.render(write_still=True)

    if fails:
        print('FAILED CHECKS:', fails)
        sys.exit(1)
    print('ALL 12-CAR MONOLITHIC CHECKS PASSED!')


if __name__ == '__main__':
    main()
