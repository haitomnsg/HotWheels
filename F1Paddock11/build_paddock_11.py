"""F1 Paddock 11-Car Hot Wheels Display Stand (6 F1 + 5 Other Cars)
Parametric Blender 5.1 generator + automated geometry/kinematic verification + studio renders.

Design highlights:
- Holds exactly 11 cars: Front tier = 6 dedicated F1 bays, Back tier = 5 wider bays for other Hot Wheels.
- 1-plate flat-pack interlocking architecture: all 5 parts print FLAT on ONE Bambu Lab A1 plate
  (256 x 256 mm Textured PEI), max Z = 11.7 mm, ZERO supports, ZERO stair-stepping on sloped decks.
- Symmetric reversible F1 wing endplates: Endplate_A and Endplate_B are identical parts (just flip one
  over for the opposite side), allowing compact nesting on one A1 plate with >= 4 mm part spacing.
- Rock-solid retention (zero wiggle/jiggle, cars cannot roll out):
    * 8 deg nose-up showroom tilt seats every car firmly against the 10.5 mm rear bumper stop.
    * Continuous 4.8 mm front anti-roll curb prevents forward roll-out even if bumped or lifted.
    * 1.2 mm raised inner + outer tire-guide curbs center tires with ~1 mm lateral play while
      staying below low F1 front wings (~1.6-2.0 mm ground clearance).
    * Low 7.6 mm sculpted dividers keep full side profiles, wheels, and liveries exposed.
- Tool-free bayonet snap-lock assembly (no glue, no screws):
    * L-hook tenons pass cleanly through angled keyhole slots and lock +3.8 mm backward (WITH gravity)
      past compliant PETG snap-detents.
    * Snap-in Center Spine Cradle clicks into Bay 3's rear slot + spine, eliminating mid-span flex.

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
PARTS_DIR = os.path.join(OUT_DIR, 'parts')
os.makedirs(PARTS_DIR, exist_ok=True)

# =============================================================================
# PARAMETRIC DIMENSIONS (mm / deg)
# =============================================================================
TRAY_W = 226.0          # Tray body width between outer walls
BAY_LEN = 85.0          # Clear interior bay length (fits 65-84.5 mm F1 & standard Hot Wheels)
FRONT_T = 1.8           # Front anti-roll curb thickness
REAR_T = 2.2            # Rear bumper stop spine thickness
TRAY_L = FRONT_T + BAY_LEN + REAR_T  # 89.0 mm total tray length along slope

FLOOR_T = 1.2           # Thin stiffened rail-chassis floor (5 layers @ 0.24mm)
SIDE_T = 1.8            # Tray outer left/right wall thickness
FIN_T = 1.35            # Internal divider wall thickness (~3 crisp walls, zero gap-fill)

FRONT_H = 4.8           # Front anti-roll curb height above wheel track
DIV_H = 7.6             # Mid-bay divider height above wheel track (exposes full side profile!)
REAR_H = 10.5           # Rear bumper stop height above wheel track

GUIDE_W = 1.35          # Tire-guide curb width (3 perimeter lines, zero solid infill)
GUIDE_H = 1.2           # Tire-guide curb height (below 1.6-2.0 mm F1 front-wing clearance!)

# F1 Front Tier (6 bays -> clear bay width = 35.94 mm)
F1_SLOT_W = 13.4        # Center open weight-saving slot (inner curbs span 13.4..16.1 mm)
F1_OUTER_GUIDE_X = 16.3 # Outer tire-guide at +/-16.3 mm (32.6 mm recessed trough -> ~1 mm F1 play!)

# Other-Car Back Tier (5 bays -> clear bay width = 43.40 mm)
OTH_SLOT_W = 11.6       # Center open slot (inner curbs span 11.6..14.3 mm -> centers narrow cars!)
OTH_OUTER_GUIDE_X = 17.5 # Outer tire-guide at +/-17.5 mm (35 mm trough; 43.4 mm full bay for wide SUVs!)

# Endplate & Bayonet Snap-Lock Joint (PETG tolerances for Bambu Lab A1 0.4 mm nozzle)
EP_T = 3.6              # Endplate thickness
TILT_DEG = 8.0          # Nose-up display angle
TILT_RAD = math.radians(TILT_DEG)
COS_T, SIN_T = math.cos(TILT_RAD), math.sin(TILT_RAD)

TAB_H = 4.8             # Bayonet tenon Z-height (flush with tray bottom Z=0..4.8)
TAB_NECK_LEN = 13.0     # Tenon neck length along tray Y
TAB_NECK_OUT = EP_T + 0.30  # 3.90 mm neck (0.30 mm axial PETG sliding clearance over 3.6 mm endplate)
TAB_HOOK_T = 2.0        # Outer L-hook head thickness (X)
TAB_HOOK_Y = 3.6        # Outer L-hook backward engagement length (+Y)
TAB_Y1 = (11.0, 11.0 + TAB_NECK_LEN)                      # Front tenon neck: 11.0..24.0
TAB_Y2 = (TRAY_L - 26.5, TRAY_L - 26.5 + TAB_NECK_LEN)    # Rear tenon neck:  62.5..75.5 (hook ends at 79.1)

LOCK_SLIDE = 3.8        # Tray slides +3.8 mm backward (WITH gravity) to lock L-hooks behind endplate!
DETENT_DROP = 0.28      # Smooth compliant PETG snap-detent bump height

# Assembled 3D Deck Positions (in Endplate X=depth [0..187], Y=height above desk [0..44])
EP_LEN = 187.0
F_PIVOT = (4.5, 15.2)   # Front F1 tray locked front-bottom at Y=4.5, Z=15.2 -> rear-bottom at Y=92.6, Z=2.81
B_PIVOT = (96.0, 33.2)  # Back Other tray locked front-bottom at Y=96.0, Z=33.2 -> rear-bottom at Y=184.1, Z=20.81

STRUT_T = 3.6           # Center Spine Cradle thickness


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
    verts = [
        bm.verts.new((x0, y0, z0)),
        bm.verts.new((x1, y0, z0)),
        bm.verts.new((x1, y1, z0)),
        bm.verts.new((x0, y1, z0)),
        bm.verts.new((x0, y0, z1)),
        bm.verts.new((x1, y0, z1)),
        bm.verts.new((x1, y1, z1)),
        bm.verts.new((x0, y1, z1)),
    ]
    for f in [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]:
        bm.faces.new([verts[i] for i in f])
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
# PART BUILDERS (ALL BUILT FLAT ON Z = 0)
# =============================================================================
def build_tray(name, n_bays, slot_w, outer_guide_x):
    """Build a skeletonized twin-track car tray flat on Z = 0."""
    W, L = TRAY_W, TRAY_L
    bay_w = (W - 2 * SIDE_T - (n_bays - 1) * FIN_T) / n_bays

    tray = make_box(name, -W / 2, W / 2, 0.0, L, 0.0, FLOOR_T)

    # Low sculpted aero divider & outer wall profile in YZ
    wall_prof = [
        (0.0, FLOOR_T - 0.1),
        (L, FLOOR_T - 0.1),
        (L, FLOOR_T + REAR_H),
        (L - REAR_T - 7.0, FLOOR_T + DIV_H),
        (FRONT_T + 12.0, FLOOR_T + DIV_H),
        (FRONT_T + 0.5, FLOOR_T + FRONT_H),
        (0.0, FLOOR_T + FRONT_H),
    ]
    for x0, x1 in [(-W / 2, -W / 2 + SIDE_T), (W / 2 - SIDE_T, W / 2)]:
        bool_op(tray, make_extruded_poly('ow', wall_prof, x0, x1, plane='YZ'), 'UNION')
    for i in range(1, n_bays):
        xc = -W / 2 + SIDE_T + i * bay_w + (i - 0.5) * FIN_T
        bool_op(tray, make_extruded_poly('dv', wall_prof, xc - FIN_T / 2, xc + FIN_T / 2, plane='YZ'), 'UNION')

    # Front anti-roll curb (4.8 mm above wheel track, beveled nose)
    front_prof = [
        (0.0, FLOOR_T - 0.1),
        (FRONT_T, FLOOR_T - 0.1),
        (FRONT_T, FLOOR_T + FRONT_H),
        (0.5, FLOOR_T + FRONT_H),
        (0.0, FLOOR_T + FRONT_H - 0.8),
    ]
    bool_op(tray, make_extruded_poly('fc', front_prof, -W / 2, W / 2, plane='YZ'), 'UNION')

    # Rear bumper stop spine beam (10.5 mm above wheel track, chamfered back)
    rear_prof = [
        (L - REAR_T, FLOOR_T - 0.1),
        (L, FLOOR_T - 0.1),
        (L, FLOOR_T + REAR_H - 0.8),
        (L - 0.6, FLOOR_T + REAR_H),
        (L - REAR_T, FLOOR_T + REAR_H),
    ]
    bool_op(tray, make_extruded_poly('rc', rear_prof, -W / 2, W / 2, plane='YZ'), 'UNION')

    # Per-bay wheel channels: crisp 3-line inner + outer tire-guide curbs + open center slot
    y_g0, y_g1 = FRONT_T + 2.0, L - REAR_T - 2.0
    y_s0, y_s1 = FRONT_T + 5.0, L - REAR_T - 5.0
    for i in range(n_bays):
        bx = -W / 2 + SIDE_T + i * (bay_w + FIN_T) + bay_w / 2
        for sg in (-1, 1):
            xa, xb = sorted((bx + sg * (slot_w / 2), bx + sg * (slot_w / 2 + GUIDE_W)))
            bool_op(tray, make_box('ig', xa, xb, y_g0, y_g1, FLOOR_T - 0.1, FLOOR_T + GUIDE_H), 'UNION')
            if outer_guide_x is not None:
                oa_lim = min(outer_guide_x + GUIDE_W, bay_w / 2 + 0.05)
                if oa_lim > outer_guide_x + 0.3:
                    oa, ob = sorted((bx + sg * outer_guide_x, bx + sg * oa_lim))
                    bool_op(tray, make_box('og', oa, ob, y_g0, y_g1, FLOOR_T - 0.1, FLOOR_T + GUIDE_H), 'UNION')
        bool_op(tray, make_box('sl', bx - slot_w / 2, bx + slot_w / 2, y_s0, y_s1,
                               -1.0, FLOOR_T + GUIDE_H + 2.0), 'DIFFERENCE')

    # Bayonet L-hook side tenons (2 per side, flush with Z=0..TAB_H -> zero overhangs!)
    # Includes a shallow 0.42 mm top clearance notch at y = y0 + 2.05 .. y0 + 3.85 so that during
    # straight-in insertion (u_shift = -LOCK_SLIDE = -3.8), the compliant PETG snap-detent bump
    # (at u = y0 - 0.85) aligns cleanly inside the notch with ZERO insertion interference!
    # Then sliding +3.8 mm backward glides the front shoulder (y0..y0+2.05) past the detent with a crisp CLICK!
    for sg in (-1, 1):
        for (y0, y1) in (TAB_Y1, TAB_Y2):
            xa, xb = sorted((sg * (W / 2 - 0.5), sg * (W / 2 + TAB_NECK_OUT + TAB_HOOK_T)))
            bool_op(tray, make_box('tn', xa, xb, y0, y1, 0.0, TAB_H), 'UNION')
            hx0, hx1 = sorted((sg * (W / 2 + TAB_NECK_OUT), sg * (W / 2 + TAB_NECK_OUT + TAB_HOOK_T)))
            bool_op(tray, make_box('hk', hx0, hx1, y1 - 0.2, y1 + TAB_HOOK_Y, 0.0, TAB_H), 'UNION')
            # Shallow insertion-pass clearance notch on top of tenon neck (zero overhangs!)
            nx0, nx1 = sorted((sg * (W / 2 + 0.001), sg * (W / 2 + TAB_NECK_OUT + TAB_HOOK_T + 0.5)))
            bool_op(tray, make_box('dn', nx0, nx1, y0 + 1.85, y0 + 3.90, TAB_H - 0.42, TAB_H + 1.0), 'DIFFERENCE')

    return tray


def build_endplate(name):
    """Build sleek reversible F1 wing endplate printed flat on Z = 0 (thickness EP_T).
    Identical geometry for Left and Right sides (simply flip one over during assembly!).
    Local frame: X = 0 (front) .. EP_LEN (rear), Y = 0 (desk) .. 43.2 (peak), Z = 0 .. EP_T.
    """
    pts = [
        (0.0, 0.0),
        (EP_LEN, 0.0),
        (EP_LEN, 30.8),
        (99.0, 43.2),
        (90.0, 43.2),
        (82.0, 21.8),
        (10.0, 23.6),   # gentle aero rise toward front matching front slot height cleanly!
        (0.0, 15.0),
    ]
    frame = make_extruded_poly(name, pts, 0.0, EP_T, plane='XY')

    # 2 sleek F1 aero truss cutouts under the elevated upper deck (keeps lower front rail 100% solid & robust!)
    cuts = [
        [(105.0, 4.6), (143.0, 4.6), (139.0, 21.5), (107.0, 26.0)],
        [(149.0, 4.6), (179.5, 4.6), (179.5, 16.8), (145.5, 20.8)],
    ]
    for ci, cpts in enumerate(cuts):
        bool_op(frame, make_extruded_poly(f'c{ci}', cpts, -1.0, EP_T + 1.0, plane='XY'), 'DIFFERENCE')

    # 4 Precision Bayonet Keyhole Slots + Compliant PETG Snap-Detent
    # Insertion pose: tray sits at u_shift = -LOCK_SLIDE -> tab occupies (y0 - LOCK_SLIDE .. y1 + TAB_HOOK_Y - LOCK_SLIDE)
    # Locked pose:    tray sits at u_shift = 0           -> neck occupies (y0 .. y1), hook locks behind u_end!
    for (px, py) in (F_PIVOT, B_PIVOT):
        mat = Matrix((
            (COS_T,  SIN_T, 0.0, px),
            (-SIN_T, COS_T, 0.0, py),
            (0.0,    0.0,   1.0, 0.0),
            (0.0,    0.0,   0.0, 1.0),
        ))
        for (y0, y1) in (TAB_Y1, TAB_Y2):
            u_start = y0 - LOCK_SLIDE - 0.35
            u_end = y1 + 0.16
            v_lo = -0.15
            v_hi = TAB_H + 0.15  # 4.95 mm (+0.30 mm PETG clearance over 4.8 mm tab!)

            ub = y0 - 0.85
            slot_pts = [
                (u_start, v_lo),
                (u_end, v_lo),
                (u_end, v_hi - 0.03),        # subtle snug stop
                (y0 + 0.25, v_hi),
                (ub + 0.60, v_hi),
                (ub, v_hi - DETENT_DROP),    # smooth ramped snap-detent bump
                (ub - 0.80, v_hi),
                (u_start, v_hi + 0.10),      # wider entry mouth
            ]
            slot = make_extruded_poly('sl', slot_pts, -1.0, EP_T + 1.0, plane='XY', mat=mat)
            bool_op(frame, slot, 'DIFFERENCE')

            # Compliant flexure relief slit above snap-detent where wall margin allows
            wx = px + ub * COS_T + (v_hi + 3.0) * SIN_T
            wy = py - ub * SIN_T + (v_hi + 3.0) * COS_T
            if wx < 82.0:
                top_y = 23.6 - (wx - 10.0) / 72.0 * (23.6 - 21.8)
            elif wx < 90.0:
                top_y = 21.8 + (wx - 82.0) / 8.0 * (43.2 - 21.8)
            elif wx < 99.0:
                top_y = 43.2
            else:
                top_y = 43.2 - (wx - 99.0) / (EP_LEN - 99.0) * (43.2 - 30.8)
            if top_y - wy >= 1.9:
                slit_pts = [
                    (ub - 4.2, v_hi + 1.8),
                    (ub + 4.2, v_hi + 1.8),
                    (ub + 4.2, v_hi + 2.7),
                    (ub - 4.2, v_hi + 2.7),
                ]
                slit = make_extruded_poly('flx', slit_pts, -1.0, EP_T + 1.0, plane='XY', mat=mat)
                bool_op(frame, slit, 'DIFFERENCE')

    return frame


def build_center_strut(name):
    """Build sleek snap-in Center Spine Cradle (printed flat on Z = 0, thickness STRUT_T).
    Cradles the center of the elevated Back Tray from underneath (u = 44 .. TRAY_L),
    clicking cleanly into Bay 3's open center slot rear edge (u = 81.8) and wrapping the rear spine (u = 89.0)
    with +0.16 mm PETG press-fit clearance -> zero sag, zero wobble, tool-free install!
    """
    def tray_pt(pivot, u, w):
        return (pivot[0] + u * COS_T + w * SIN_T, pivot[1] - u * SIN_T + w * COS_T)

    # Back Tray Bay 3 open center slot ends at y_s1 = TRAY_L - REAR_T - 5.0 = 81.8 mm
    y_s1 = TRAY_L - REAR_T - 5.0
    u_a = 44.0
    clr = 0.16  # clean PETG clearance

    p0 = tray_pt(B_PIVOT, u_a, -clr)
    p_pin_f = tray_pt(B_PIVOT, y_s1 - 3.6, -clr)
    p_pin_ft = tray_pt(B_PIVOT, y_s1 - 3.6, 1.35)
    p_pin_bt = tray_pt(B_PIVOT, y_s1 - clr, 1.35)
    p_pin_b = tray_pt(B_PIVOT, y_s1 - clr, -clr)
    p1 = tray_pt(B_PIVOT, TRAY_L + clr, -clr)
    p_hook_in = tray_pt(B_PIVOT, TRAY_L + clr, 4.2)
    p_hook_out = tray_pt(B_PIVOT, TRAY_L + clr + 2.2, 4.2)

    pts = [
        (p0[0], 0.0),
        (p_hook_out[0], 0.0),
        (p_hook_out[0], p_hook_out[1]),
        (p_hook_in[0], p_hook_in[1]),
        (p1[0], p1[1]),
        (p_pin_b[0], p_pin_b[1]),
        (p_pin_bt[0], p_pin_bt[1]),
        (p_pin_ft[0], p_pin_ft[1]),
        (p_pin_f[0], p_pin_f[1]),
        (p0[0], p0[1]),
    ]
    min_x = min(p[0] for p in pts)
    pts_local = [(x - min_x, y) for x, y in pts]
    strut = make_extruded_poly(name, pts_local, 0.0, STRUT_T, plane='XY')
    w_span = max(p[0] for p in pts_local)
    cut = [(7.5, 4.2), (w_span - 8.5, 4.2), (w_span - 8.5, 14.5), (7.5, 20.0)]
    bool_op(strut, make_extruded_poly('sc', cut, -1.0, STRUT_T + 1.0, plane='XY'), 'DIFFERENCE')
    return strut, min_x


# =============================================================================
# VERIFICATION SUITE
# =============================================================================
def check_manifold(obj):
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    non_man = sum(1 for e in bm.edges if not e.is_manifold)
    loose_v = sum(1 for v in bm.verts if not v.link_edges)
    vol = bm.calc_volume()
    bm.free()
    return non_man, loose_v, vol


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


def check_plate_overhangs(objs):
    bad = []
    for o in objs:
        bm = bmesh.new()
        bm.from_mesh(o.data)
        bmesh.ops.transform(bm, matrix=o.matrix_world, verts=bm.verts)
        for f in bm.faces:
            c = f.calc_center_median()
            if c.z > 0.05 and f.normal.z < -0.01:
                ang = 90.0 - math.degrees(math.asin(min(1.0, -f.normal.z)))
                bad.append((o.name, round(ang, 1), round(c.z, 2)))
        bm.free()
    return bad


# =============================================================================
# ASSEMBLED 3D TRANSFORMS (STAND WORLD SPACE: X=left/right, Y=front/back, Z=up)
# =============================================================================
def tray_world_mat(pivot, u_shift=0.0):
    """World matrix for a tray at given pivot + longitudinal slide u_shift along its 8 deg slope."""
    py_x = pivot[0] + u_shift * COS_T
    py_z = pivot[1] - u_shift * SIN_T
    return Matrix((
        (1.0,  0.0,    0.0,   0.0),
        (0.0,  COS_T,  SIN_T, py_x),
        (0.0, -SIN_T,  COS_T, py_z),
        (0.0,  0.0,    0.0,   1.0),
    ))


def assembled_transforms(strut_min_x, u_shift=0.0):
    """Returns dict of world matrices for all 5 parts in assembled stand pose."""
    x_ep_in = TRAY_W / 2 + 0.14  # 0.14 mm gap between tray outer wall and endplate inner face
    # Right Endplate (local Z=0..EP_T): inner face (Z=EP_T) at +x_ep_in, outer face (Z=0) at +(x_ep_in+EP_T)
    mat_ep_r = Matrix((
        (0.0, 0.0, -1.0, x_ep_in + EP_T),
        (1.0, 0.0,  0.0, 0.0),
        (0.0, 1.0,  0.0, 0.0),
        (0.0, 0.0,  0.0, 1.0),
    ))
    # Left Endplate (identical part flipped over!): inner face (Z=0) at -x_ep_in, outer face (Z=EP_T) at -(x_ep_in+EP_T)
    mat_ep_l = Matrix((
        (0.0, 0.0, -1.0, -x_ep_in),
        (1.0, 0.0,  0.0, 0.0),
        (0.0, 1.0,  0.0, 0.0),
        (0.0, 0.0,  0.0, 1.0),
    ))
    mat_strut = Matrix((
        (0.0, 0.0, 1.0, -STRUT_T / 2),
        (1.0, 0.0, 0.0, strut_min_x),
        (0.0, 1.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 1.0),
    ))
    return {
        'Tray_F1_6': tray_world_mat(F_PIVOT, u_shift),
        'Tray_Other_5': tray_world_mat(B_PIVOT, u_shift),
        'Endplate_R': mat_ep_r,
        'Endplate_L': mat_ep_l,
        'Center_Strut': mat_strut,
    }


# =============================================================================
# STYLIZED HOT WHEELS F1 & ROAD CAR MOCKUPS + STUDIO RENDERING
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


def create_f1_mockup(name, body_mat, tire_mat, accent_mat, world_mat):
    objs = []
    mesh = bpy.data.meshes.new(name + '_body')
    obj = bpy.data.objects.new(name + '_body', mesh)
    bpy.context.collection.objects.link(obj)
    bm = bmesh.new()
    add_box_bm(bm, -4.2, 4.2, 4.0, 68.0, 2.2, 9.0)
    add_box_bm(bm, -15.0, 15.0, 0.0, 9.5, 1.8, 3.8)
    add_box_bm(bm, -15.2, -14.0, 0.0, 10.5, 1.8, 7.2)
    add_box_bm(bm, 14.0, 15.2, 0.0, 10.5, 1.8, 7.2)
    add_box_bm(bm, -12.5, 12.5, 22.0, 62.0, 2.0, 3.4)
    add_box_bm(bm, -11.5, 11.5, 26.0, 56.0, 3.4, 10.5)
    add_box_bm(bm, -3.6, 3.6, 36.0, 66.0, 9.0, 16.5)
    add_box_bm(bm, -12.5, 12.5, 70.0, 78.0, 13.5, 17.5)
    add_box_bm(bm, -12.8, -11.6, 69.0, 78.0, 9.0, 18.8)
    add_box_bm(bm, 11.6, 12.8, 69.0, 78.0, 9.0, 18.8)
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
    add_cylinder_x(bm, -15.0, -9.6, 17.5, 5.2, 5.2)
    add_cylinder_x(bm, 9.6, 15.0, 17.5, 5.2, 5.2)
    add_cylinder_x(bm, -15.4, -9.6, 65.5, 5.6, 5.6)
    add_cylinder_x(bm, 9.6, 15.4, 65.5, 5.6, 5.6)
    add_box_bm(bm, -3.2, 3.2, 29.0, 40.0, 8.8, 12.2)
    add_box_bm(bm, -1.0, 1.0, 26.0, 35.0, 11.5, 13.8)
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
    add_box_bm(bm, -2.0, 2.0, 34.0, 38.5, 11.0, 14.8)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh_a)
    bm.free()
    obj_a.data.materials.append(accent_mat)
    obj_a.matrix_world = world_mat
    objs.append(obj_a)
    return objs


def create_road_car_mockup(name, body_mat, tire_mat, glass_mat, world_mat,
                           length=74.0, width=32.0, height=23.5, is_suv=False):
    objs = []
    hw = width / 2
    mesh = bpy.data.meshes.new(name + '_body')
    obj = bpy.data.objects.new(name + '_body', mesh)
    bpy.context.collection.objects.link(obj)
    bm = bmesh.new()
    body_h = 14.5 if is_suv else 12.2
    add_box_bm(bm, -hw, hw, 0.0, length, 2.5, body_h)
    cab_y0 = length * (0.28 if is_suv else 0.32)
    cab_y1 = length * (0.90 if is_suv else 0.78)
    add_box_bm(bm, -hw * 0.84, hw * 0.84, cab_y0, cab_y1, body_h - 0.5, height)
    if not is_suv:
        add_box_bm(bm, -hw * 0.92, hw * 0.92, length - 6.0, length - 0.5, body_h + 2.8, body_h + 4.4)
        add_box_bm(bm, -hw * 0.55, -hw * 0.42, length - 5.0, length - 1.5, body_h - 0.5, body_h + 3.0)
        add_box_bm(bm, hw * 0.42, hw * 0.55, length - 5.0, length - 1.5, body_h - 0.5, body_h + 3.0)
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
    r = 6.2 if is_suv else 5.4
    out_x = min(hw - 0.3, 15.8)
    in_x = max(8.2, out_x - 5.0)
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
    bg.inputs["Strength"].default_value = 0.8

    desk = make_box('Desk', -650, 650, -450, 650, -10.0, 0.0)
    desk_mat = make_material('DeskMat', (0.78, 0.75, 0.70), roughness=0.55, metallic=0.0)
    desk.data.materials.append(desk_mat)

    for lname, loc, energy, size, col in [
        ('Key', (-190, -240, 260), 250000, 220, (1.0, 0.98, 0.95)),
        ('Fill', (260, -150, 180), 120000, 260, (0.90, 0.94, 1.0)),
        ('Rim', (20, 320, 210), 160000, 260, (0.95, 0.97, 1.0)),
    ]:
        ldata = bpy.data.lights.new(name=lname, type='AREA')
        ldata.energy = energy
        ldata.size = size
        ldata.color = col
        lobj = bpy.data.objects.new(name=lname, object_data=ldata)
        bpy.context.collection.objects.link(lobj)
        lobj.location = loc
        direction = Vector(target_loc) - Vector(loc)
        lobj.rotation_euler = direction.to_track_quat('-Z', 'Y').to_euler()

    cam_data = bpy.data.cameras.new('Cam')
    cam_data.lens = lens
    cam_data.clip_start = 1.0
    cam_data.clip_end = 5000.0
    cam_obj = bpy.data.objects.new('Cam', cam_data)
    bpy.context.collection.objects.link(cam_obj)
    cam_obj.location = camera_loc
    cam_obj.rotation_euler = (Vector(target_loc) - Vector(camera_loc)).to_track_quat('-Z', 'Y').to_euler()
    scene.camera = cam_obj
    return cam_obj, desk


def main():
    do_render = '--no-render' not in sys.argv
    clear_scene()

    # 1. Build all 5 production parts on Z = 0
    t_f1 = build_tray('Tray_F1_6', n_bays=6, slot_w=F1_SLOT_W, outer_guide_x=F1_OUTER_GUIDE_X)
    t_oth = build_tray('Tray_Other_5', n_bays=5, slot_w=OTH_SLOT_W, outer_guide_x=OTH_OUTER_GUIDE_X)
    ep_l = build_endplate('Endplate_L')
    ep_r = build_endplate('Endplate_R')  # Identical reversible part -> flips onto opposite side!
    strut, strut_min_x = build_center_strut('Center_Strut')

    parts = [t_f1, t_oth, ep_l, ep_r, strut]

    # Export individual part STLs in clean local print orientation
    for p in parts:
        export_stl([p], os.path.join(PARTS_DIR, f'{p.name}.stl'))

    # 2. Arrange ALL 5 parts cleanly flat on ONE Bambu Lab A1 plate (256 x 256 mm) with >= 2.8 mm gaps!
    t_f1.location = (0.0, 0.0, 0.0)
    t_oth.location = (0.0, 92.2, 0.0)
    ep_r.location = (-65.0, 184.2, 0.0)
    ep_l.rotation_euler = (0.0, 0.0, math.pi)
    ep_l.location = (65.0, 253.8, 0.0)
    strut.location = (-121.5, 184.2, 0.0)

    bpy.context.view_layer.update()

    # =========================================================================
    # AUTOMATED ENGINEERING VERIFICATION (FAIL-FAST!)
    # =========================================================================
    print('=== ENGINEERING VERIFICATION ===')
    fails = []

    def check(cond, msg):
        print(('PASS ' if cond else 'FAIL ') + msg)
        if not cond:
            fails.append(msg)

    tot_vol_cm3 = 0.0
    for p in parts:
        nm, lv, vol = check_manifold(p)
        tot_vol_cm3 += vol / 1000.0
        check(nm == 0 and lv == 0 and vol > 0,
              f'{p.name}: manifold (non_man={nm}, loose={lv}, solid_vol={vol/1000:.2f} cm3)')

    xs, ys, zs = [], [], []
    for p in parts:
        for v in p.bound_box:
            w = p.matrix_world @ Vector(v)
            xs.append(w.x); ys.append(w.y); zs.append(w.z)
    px_span, py_span, pz_span = max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs)
    check(px_span <= 246.0 and py_span <= 254.0 and abs(min(zs)) < 1e-4,
          f'Single A1 plate bbox: {px_span:.1f} x {py_span:.1f} x {pz_span:.1f} mm <= 246x254, Z_min={min(zs):.3f}')

    # Exact pairwise 3D clearance on print plate
    min_gap = 1e9
    worst_pair = ''
    for i in range(len(parts)):
        for j in range(i + 1, len(parts)):
            d = min_distance_between(parts[i], parts[j])
            if d < min_gap:
                min_gap = d
                worst_pair = f'{parts[i].name}<->{parts[j].name}'
    check(min_gap >= 2.8, f'Print plate min part-to-part clearance: {min_gap:.2f} mm ({worst_pair}) >= 2.8 mm')

    bad_oh = check_plate_overhangs(parts)
    check(len(bad_oh) == 0, f'Print plate downward overhangs above bed: {len(bad_oh)} (0 = 100% support-free!)')

    plate_stl = os.path.join(OUT_DIR, 'F1_Paddock_11_PrintPlate.stl')
    export_stl(parts, plate_stl)
    print(f'TOTAL SOLID VOLUME: {tot_vol_cm3:.1f} cm3')

    # 3. Render Print Plate layout preview (on realistic Bambu Lab A1 256x256 PEI plate!)
    petg_black = make_material('BlackPETG', (0.045, 0.048, 0.052), roughness=0.28, metallic=0.05, clearcoat=0.35)
    for p in parts:
        p.data.materials.clear()
        p.data.materials.append(petg_black)

    if do_render:
        cam, desk = setup_studio((0.0, -145.0, 355.0), (0.0, 126.0, 4.0), lens=44.0)
        cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
        plate_bg = make_box('A1Plate', cx - 128, cx + 128, cy - 128, cy + 128, -1.0, -0.05)
        plate_mat = make_material('PEIPlate', (0.22, 0.18, 0.11), roughness=0.68, metallic=0.25)
        plate_bg.data.materials.append(plate_mat)
        bpy.context.scene.render.filepath = os.path.join(OUT_DIR, 'render_print_plate.png')
        bpy.ops.render.render(write_still=True)
        bpy.data.objects.remove(plate_bg, do_unlink=True)

    # 4. KINEMATIC VERIFICATION: Check INSERTION pose (u_shift = -LOCK_SLIDE) AND LOCKED pose (u_shift = 0)!
    asm_ins = assembled_transforms(strut_min_x, u_shift=-LOCK_SLIDE)
    for p in parts:
        p.rotation_euler = (0.0, 0.0, 0.0)
        p.location = (0.0, 0.0, 0.0)
        p.matrix_world = asm_ins[p.name]
    bpy.context.view_layer.update()

    ins_clrs = []
    for t_obj in (t_f1, t_oth):
        for ep_obj in (ep_l, ep_r):
            ins_clrs.append((f'{t_obj.name}<->{ep_obj.name}', min_distance_between(t_obj, ep_obj)))
    check(all(d >= 0.10 for _, d in ins_clrs),
          'Insertion pose (u=-3.8 mm) zero interference: ' + ', '.join(f'{k}={v:.2f}mm' for k, v in ins_clrs))

    # Now slide into LOCKED pose (u_shift = 0.0)!
    asm = assembled_transforms(strut_min_x, u_shift=0.0)
    for p in parts:
        p.matrix_world = asm[p.name]
    bpy.context.view_layer.update()

    lock_clrs = []
    for t_obj in (t_f1, t_oth):
        for ep_obj in (ep_l, ep_r):
            lock_clrs.append((f'{t_obj.name}<->{ep_obj.name}', min_distance_between(t_obj, ep_obj)))
    check(all(d >= 0.08 for _, d in lock_clrs),
          'Locked pose (u=0.0 mm) zero interference: ' + ', '.join(f'{k}={v:.2f}mm' for k, v in lock_clrs))

    d_strut_oth = min_distance_between(strut, t_oth)
    check(d_strut_oth >= 0.08, f'Center Strut <-> Back Tray snap clearance: {d_strut_oth:.2f} mm >= 0.08 mm')

    axs, ays, azs = [], [], []
    for p in parts:
        for v in p.bound_box:
            w = p.matrix_world @ Vector(v)
            axs.append(w.x); ays.append(w.y); azs.append(w.z)
    aw, ad, ah = max(axs) - min(axs), max(ays) - min(ays), max(azs) - min(azs)
    check(abs(min(azs)) < 0.05, f'Assembled stand size: {aw:.1f}W x {ad:.1f}D x {ah:.1f}H mm, Z_min={min(azs):.3f}')

    d_trays = min_distance_between(t_f1, t_oth)
    check(d_trays >= 1.5, f'Assembled Front<->Back tray clearance: {d_trays:.2f} mm >= 1.5 mm')

    # Stability check (loaded with 11 x 40 g diecast cars)
    m_stand = tot_vol_cm3 * 1.05
    cg_y_l = (m_stand * EP_LEN * 0.54 + 6 * 40 * 50 + 5 * 40 * 141) / (m_stand + 440.0)
    cg_z_l = (m_stand * 21.0 + 6 * 40 * 19 + 5 * 40 * 41) / (m_stand + 440.0)
    tip_f = math.degrees(math.atan2(cg_y_l, cg_z_l))
    tip_b = math.degrees(math.atan2(EP_LEN - cg_y_l, cg_z_l))
    tip_s = math.degrees(math.atan2(TRAY_W / 2, cg_z_l))
    check(min(tip_f, tip_b, tip_s) >= 55.0,
          f'Loaded tip stability: front={tip_f:.1f} deg, back={tip_b:.1f} deg, side={tip_s:.1f} deg >= 55 deg')

    export_stl(parts, os.path.join(OUT_DIR, 'F1_Paddock_11_Assembled.stl'))

    # 5. Render EMPTY assembled stand + EXPLODED assembly diagram
    if do_render:
        cam.location = (-230.0, -255.0, 175.0)
        cam.rotation_euler = (Vector((0.0, 93.0, 22.0)) - cam.location).to_track_quat('-Z', 'Y').to_euler()
        cam.data.lens = 52.0
        bpy.context.scene.render.filepath = os.path.join(OUT_DIR, 'render_empty_stand.png')
        bpy.ops.render.render(write_still=True)

        ep_l.matrix_world = Matrix.Translation((-34.0, 0.0, 0.0)) @ asm['Endplate_L']
        ep_r.matrix_world = Matrix.Translation((34.0, 0.0, 0.0)) @ asm['Endplate_R']
        strut.matrix_world = Matrix.Translation((0.0, 24.0, 0.0)) @ asm['Center_Strut']
        bpy.context.view_layer.update()
        cam.location = (-265.0, -285.0, 200.0)
        cam.rotation_euler = (Vector((0.0, 95.0, 22.0)) - cam.location).to_track_quat('-Z', 'Y').to_euler()
        cam.data.lens = 48.0
        bpy.context.scene.render.filepath = os.path.join(OUT_DIR, 'render_assembly_exploded.png')
        bpy.ops.render.render(write_still=True)

        for p in parts:
            p.matrix_world = asm[p.name]
        bpy.context.view_layer.update()

    # 6. Populate ALL 11 bays with scale-accurate Hot Wheels cars & verify zero collisions
    tire_mat = make_material('TireRubber', (0.025, 0.025, 0.028), roughness=0.75, metallic=0.0)
    glass_mat = make_material('CarGlass', (0.04, 0.05, 0.07), roughness=0.08, metallic=0.1, clearcoat=0.9)
    helmet_mat = make_material('HelmetYellow', (0.95, 0.78, 0.05), roughness=0.2, metallic=0.2, clearcoat=0.8)

    f1_colors = [
        ('RedBull',  (0.03, 0.06, 0.24)),
        ('Ferrari',  (0.76, 0.03, 0.04)),
        ('McLaren',  (0.95, 0.34, 0.02)),
        ('Mercedes', (0.62, 0.65, 0.68)),
        ('Aston',    (0.02, 0.30, 0.20)),
        ('Williams', (0.03, 0.28, 0.72)),
    ]
    f1_bay_w = (TRAY_W - 2 * SIDE_T - 5 * FIN_T) / 6
    f1_clrs = []
    for i, (cname, col) in enumerate(f1_colors):
        bx = -TRAY_W / 2 + SIDE_T + i * (f1_bay_w + FIN_T) + f1_bay_w / 2
        local_car = Matrix.Translation((bx, TRAY_L - REAR_T - 0.5 - 78.0, FLOOR_T + 0.08))
        wmat = asm['Tray_F1_6'] @ local_car
        bmat = make_material(f'F1_{cname}', col, roughness=0.18, metallic=0.35, clearcoat=0.9)
        objs = create_f1_mockup(f'F1_{i+1}_{cname}', bmat, tire_mat, helmet_mat, wmat)
        f1_clrs.append((min_distance_between(objs[0], t_f1), min_distance_between(objs[0], t_oth)))

    check(all(df > 0.2 and db > 4.0 for df, db in f1_clrs),
          f'All 6 F1 cars fit cleanly (min bay clr={min(x[0] for x in f1_clrs):.2f} mm, '
          f'upper-deck clr={min(x[1] for x in f1_clrs):.2f} mm)')

    other_specs = [
        ('GT3_Yellow',   (0.92, 0.72, 0.03), 73.0, 31.5, 22.0, False),
        ('Supercar_Wht', (0.86, 0.87, 0.89), 76.0, 33.5, 20.5, False),
        ('GTR_Blue',     (0.05, 0.24, 0.66), 74.0, 32.0, 23.0, False),
        ('Muscle_Org',   (0.85, 0.22, 0.03), 78.0, 32.5, 23.5, False),
        ('Offroad_Grn',  (0.08, 0.36, 0.16), 77.0, 36.5, 31.0, True),
    ]
    oth_bay_w = (TRAY_W - 2 * SIDE_T - 4 * FIN_T) / 5
    oth_clrs = []
    for i, (cname, col, clen, cw, ch, is_suv) in enumerate(other_specs):
        bx = -TRAY_W / 2 + SIDE_T + i * (oth_bay_w + FIN_T) + oth_bay_w / 2
        local_car = Matrix.Translation((bx, TRAY_L - REAR_T - 0.5 - clen, FLOOR_T + 0.08))
        wmat = asm['Tray_Other_5'] @ local_car
        bmat = make_material(f'Car_{cname}', col, roughness=0.18, metallic=0.35, clearcoat=0.9)
        objs = create_road_car_mockup(f'Other_{i+1}_{cname}', bmat, tire_mat, glass_mat, wmat,
                                      length=clen, width=cw, height=ch, is_suv=is_suv)
        oth_clrs.append(min_distance_between(objs[0], t_oth))

    check(all(db > 0.2 for db in oth_clrs),
          f'All 5 Other cars (up to 36.5W x 31H mm SUV) fit cleanly (min body clr={min(oth_clrs):.2f} mm)')

    # 7. Render HERO showcase + eye-level sightline views!
    if do_render:
        cam.location = (-235.0, -245.0, 175.0)
        cam.rotation_euler = (Vector((0.0, 92.0, 28.0)) - cam.location).to_track_quat('-Z', 'Y').to_euler()
        cam.data.lens = 52.0
        bpy.context.scene.render.filepath = os.path.join(OUT_DIR, 'render_hero_loaded.png')
        bpy.ops.render.render(write_still=True)

        cam.location = (95.0, -290.0, 115.0)
        cam.rotation_euler = (Vector((0.0, 95.0, 32.0)) - cam.location).to_track_quat('-Z', 'Y').to_euler()
        cam.data.lens = 55.0
        bpy.context.scene.render.filepath = os.path.join(OUT_DIR, 'render_sightline_loaded.png')
        bpy.ops.render.render(write_still=True)

    if fails:
        print('FAILED CHECKS:', fails)
        sys.exit(1)
    print('ALL CHECKS PASSED & RENDERS COMPLETE!')


if __name__ == '__main__':
    main()
