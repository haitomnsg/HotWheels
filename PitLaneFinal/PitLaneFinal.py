"""Pit Lane - 6-car Hot Wheels display, final lean version (Fusion API script).

Two stepped tiers x 3 bays. No text. Each bay floor tilts back TILT deg so the car
rolls against the rear stop; two shallow wheel channels keep it straight. The
back tier is hollowed from underneath with pointed (45 deg) roofs so it prints
without supports and uses less filament.

All sizes follow from the CAR_* numbers: measure your biggest car, edit them,
and re-run. The script then MEASURES the built model (probing the real solid)
and raises an error if any target fails, so a bad parameter set cannot export.
Units: mm / deg here; Fusion's API works in cm (MM converts).
"""
import adsk.core, adsk.fusion, math, os

# ------------------------------------------------------------------ inputs
CAR_L_MAX = 85.0      # longest car you own
CAR_W_MAX = 40.0      # widest car
CAR_H_MAX = 40.0      # tallest car
L_CLEAR = 7.0         # extra length so a car drops in without fiddling
W_CLEAR = 2.0         # extra width
HOLLOW = False        # hollow the back tier from below. Measured in Bambu Studio (A1, PLA):
                      #   2 walls + 8% lightning: solid 138.6 g / 4h47 vs hollow 150.1 g / 5h17 -> keep solid
                      #   15% grid (default):      solid 217.7 g        vs hollow 197.8 g        -> hollow only helps here

# ------------------------------------------------------------------ derived / style
BL = CAR_L_MAX + L_CLEAR          # bay length along the floor
BW = CAR_W_MAX + W_CLEAR          # bay inner width
POCKET_H = CAR_H_MAX + 6.0        # bay air-space height used for the cuts
FIN = 2.4                         # divider thickness (6 perimeters at 0.4 mm)
SIDE = 3.0                        # outer side walls
TILT = 6.0                        # floor slope toward rear stop (deg)
FH = 13.0                         # divider / rear-stop height above the floor
NOSE, NOSE_ANG = 4.0, 35.0        # divider front starts NOSE high and ramps up
CH_IN, CH_OUT, CH_D, CH_LIP = 6.0, 17.0, 1.2, 3.0   # wheel channels: |x| span, depth, front lip
MIN_FLOOR = 2.5                   # floor under the channels
STEP = 30.0                       # back tier sits this much higher
REAR_T = 4.5                      # back tier rear-stop wall at floor level
BACK_CHAMFER = 50.0               # rear under-cut angle from horizontal (>=45 prints clean)
APRON_D, APRON_H = 8.0, 5.0       # checkered front strip
CHECK, CHECK_D = 4.0, 0.6
CAV_INSET, ROOF_T, CAV_FRONT, CAV_BACK = 0.8, 2.0, 3.0, 30.0   # back-tier hollows

MM = 0.1
app = adsk.core.Application.get()
tbm = adsk.fusion.TemporaryBRepManager.get()

S6, C6, T6 = (f(math.radians(TILT)) for f in (math.sin, math.cos, math.tan))
DROP = BL * T6
F1 = max(14.0, DROP + CH_D + MIN_FLOOR)           # front tier floor height at its front edge
F2 = F1 + STEP
HALF = (3 * BW + 2 * FIN + 2 * SIDE) / 2
XS = [-(BW + FIN), 0.0, BW + FIN]
TD1 = BL * C6 + POCKET_H * S6 + 1.0               # front tier depth: its leaned pocket stays out of tier 2
TD2 = BL * C6 + REAR_T
Y1, Y2, YR = -TD1, 0.0, TD2
TIERS = ((Y1, F1), (Y2, F2))

# targets (pass/fail)
T_BED = 230.0
T_TIP = 25.0
T_OVERHANG = 40.0


def P(x, y, z):
    return adsk.core.Point3D.create(x * MM, y * MM, z * MM)


def V(x, y, z):
    return adsk.core.Vector3D.create(x, y, z)


class Frame:
    def __init__(s, o, u, v, w):
        s.o, s.u, s.v, s.w = o, u, v, w

    def pt(s, x, y, z):
        return tuple(s.o[i] + x * s.u[i] + y * s.v[i] + z * s.w[i] for i in range(3))

    def moved(s, x, y, z):
        return Frame(s.pt(x, y, z), s.u, s.v, s.w)

    def tilted(s, deg):
        """Rotate about u; positive deg makes +v head downward."""
        a = math.radians(deg)
        c, sn = math.cos(a), math.sin(a)
        v = tuple(c * s.v[i] - sn * s.w[i] for i in range(3))
        w = tuple(sn * s.v[i] + c * s.w[i] for i in range(3))
        return Frame(s.o, s.u, v, w)

    def rolled(s, deg):
        """Rotate about v (u toward w)."""
        a = math.radians(deg)
        c, sn = math.cos(a), math.sin(a)
        u = tuple(c * s.u[i] + sn * s.w[i] for i in range(3))
        w = tuple(-sn * s.u[i] + c * s.w[i] for i in range(3))
        return Frame(s.o, u, s.v, w)


W0 = Frame((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def fbox(f, x0, x1, y0, y1, z0, z1):
    c = f.pt((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)
    obb = adsk.core.OrientedBoundingBox3D.create(
        P(*c), V(*f.u), V(*f.v), (x1 - x0) * MM, (y1 - y0) * MM, (z1 - z0) * MM)
    return tbm.createBox(obb)


def boolean(a, b, kind):
    if not tbm.booleanOperation(a, b, kind):
        raise RuntimeError('boolean failed')


def U(a, b):
    boolean(a, b, adsk.fusion.BooleanTypes.UnionBooleanType)


def D(a, b):
    boolean(a, b, adsk.fusion.BooleanTypes.DifferenceBooleanType)


def I(a, b):
    boolean(a, b, adsk.fusion.BooleanTypes.IntersectionBooleanType)


def clipped(tool, y0, y1, z0=-500.0, z1=500.0):
    I(tool, fbox(W0, -500, 500, y0, y1, z0, z1))
    return tool


# ------------------------------------------------------------------ geometry
def build():
    body = fbox(W0, -HALF, HALF, Y1, 0.0, 0, F1 + FH + 1)
    U(body, fbox(W0, -HALF, HALF, 0.0, YR, 0, F2 + FH + 1))
    U(body, fbox(W0, -HALF, HALF, Y1 - APRON_D, Y1 + 0.5, 0, APRON_H))

    for (yf, F) in TIERS:
        y_hi = 0.0 if yf < 0 else 500.0
        # divider / stop tops run parallel to the floor, FH above it
        D(body, clipped(fbox(W0.moved(0, yf, F + FH).tilted(TILT), -500, 500, -50, 300, 0, 200), yf - 5, y_hi))
        # divider noses ramp up from NOSE above the floor
        D(body, clipped(fbox(W0.moved(0, yf, F + NOSE).tilted(-NOSE_ANG), -500, 500, -20, 80, 0, 200), yf - 8, yf + 40))
        for xc in XS:
            ft = W0.moved(xc, yf, F).tilted(TILT)
            D(body, fbox(ft, -BW / 2, BW / 2, -12, BL, 0, POCKET_H))
            for sg in (-1, 1):
                x0, x1 = sorted((sg * CH_IN, sg * CH_OUT))
                D(body, fbox(ft, x0, x1, CH_LIP, BL, -CH_D, 0.5))

    # rear under-cut
    zc = F2 - DROP - CH_D - 3.0
    a = math.radians(BACK_CHAMFER)
    D(body, fbox(Frame((0.0, YR, zc), (1.0, 0.0, 0.0), (0.0, -math.cos(a), -math.sin(a)),
                       (0.0, math.sin(a), -math.cos(a))), -500, 500, -300, 300, 0, 300))

    # back-tier hollows: open at the bed, pointed 45-deg roof that follows the floor
    if HOLLOW:
        hw = BW / 2 - CAV_INSET
        zt = -(CH_D + ROOF_T) - hw                     # roof shoulders, local to the bay floor frame
        s = hw * math.sqrt(2)
        for xc in XS:
            ft = W0.moved(xc, Y2, F2).tilted(TILT)
            cav = fbox(ft, -hw, hw, -50, 200, -200, zt)
            U(cav, fbox(ft.moved(0, 0, zt).rolled(45), -s / 2, s / 2, -50, 200, -s / 2, s / 2))
            D(body, clipped(cav, Y2 + CAV_FRONT, YR - CAV_BACK, -1.0, 500.0))

    # checkered apron
    nchk = int(round(2 * HALF / CHECK))
    sq = 2 * HALF / nchk
    rows = int(round(APRON_D / CHECK))
    rh = APRON_D / rows
    for r in range(rows):
        for i in range(nchk):
            if (i + r) % 2 == 0:
                D(body, fbox(W0, -HALF + i * sq, -HALF + (i + 1) * sq,
                             Y1 - APRON_D + r * rh, Y1 - APRON_D + (r + 1) * rh,
                             APRON_H - CHECK_D, APRON_H + 1))
    return body


# ------------------------------------------------------------------ measurement (probes the real solid)
INSIDE = adsk.fusion.PointContainment.PointInsidePointContainment


def solid_at(body, p):
    return body.pointContainment(P(*p)) == INSIDE


def run_until(body, f, start, direction, want_inside, limit, step=0.1):
    """March from local point `start` along local `direction`; return distance at first change to want_inside."""
    def at(d):
        return solid_at(body, f.pt(*(start[i] + d * direction[i] for i in range(3))))

    d = 0.0
    while d <= limit:
        if at(d) == want_inside:
            if d == 0.0:
                return 0.0
            lo, hi = d - step, d                      # bisect the last step to ~0.001 mm
            for _ in range(7):
                mid = (lo + hi) / 2
                if at(mid) == want_inside:
                    hi = mid
                else:
                    lo = mid
            return hi
        d += step
    return None


# probe heights (local, above the bay floor). Only the top one may pass over the stop.
Z_LOW, Z_MID, Z_TOP = 1.0, FH * 0.8, CAR_H_MAX - 1.0


def measure_bays(body):
    rows = []
    for (yf, F) in TIERS:
        for xc in XS:
            ft = W0.moved(xc, yf, F).tilted(TILT)
            # clear length from the bay front edge to the rear stop. Low and mid probes must hit the stop
            # (None = missing/short stop = fail); the top probe may pass over a stop shorter than the car.
            lens = []
            for zl in (Z_LOW, Z_MID, Z_TOP):
                d = run_until(body, ft, (0.0, -2.0, zl), (0, 1, 0), True, BL + 40)
                lens.append((999.0 if zl == Z_TOP else None) if d is None else d - 2.0)
            # rear stop height and thickness for this bay
            sh = run_until(body, ft, (0.0, BL + 1.0, 0.0), (0, 0, 1), False, 200)
            st = run_until(body, ft, (0.0, BL + 0.01, FH - 0.5), (0, 1, 0), False, 30)
            st = 30.0 if st is None else st              # solid for >= 30 mm (front tier backs onto the riser)
            # floor thickness at the centre land (mid bay)
            roof = run_until(body, ft, (0.0, BL / 2, -0.01), (0, 0, -1), False, 200)
            # clear width at mid-bay, below divider tops
            wids = []
            for zl in (1.0, FH - 1.0):
                l = run_until(body, ft, (0.0, BL / 2, zl), (-1, 0, 0), True, 60)
                r = run_until(body, ft, (0.0, BL / 2, zl), (1, 0, 0), True, 60)
                wids.append(None if (l is None or r is None) else l + r)
            # floor under a channel at the rear end (thinnest point)
            fl = run_until(body, ft, (CH_IN + 1, BL - 1.0, -CH_D - 0.01), (0, 0, -1), False, 200)
            rows.append(dict(bay=(yf, xc), length=lens, width=wids, floor=fl, roof=roof, stop_h=sh, stop_t=st))
    # divider thickness: each of the 4 dividers, at mid length, 3 mm above the floor
    fins = []
    for (yf, F) in TIERS:
        for xc in XS[:2]:
            ft = W0.moved(xc, yf, F).tilted(TILT)
            x_in = run_until(body, ft, (0.0, BL / 2, 3.0), (1, 0, 0), True, 60)
            x_out = run_until(body, ft, (x_in + 0.001, BL / 2, 3.0), (1, 0, 0), False, 30) if x_in is not None else None
            fins.append(None if x_out is None else x_out + 0.001)
    return rows, fins


def downward_faces(body):
    out = []
    for f in body.faces:
        p = f.pointOnFace
        ok, n = f.evaluator.getNormalAtPoint(p)
        if n.z < -0.01 and p.z * 10 > 0.05:
            out.append(round(90 - math.degrees(math.asin(min(1.0, -n.z))), 1))
    return out


def stability(body, car_g=40.0):
    cg = body.physicalProperties.centerOfMass
    m = body.volume * 1.24
    xs, ys = [], []
    for f in body.faces:
        if isinstance(f.geometry, adsk.core.Plane) and abs(f.pointOnFace.z) < 1e-4:
            fb = f.boundingBox
            xs += [fb.minPoint.x, fb.maxPoint.x]
            ys += [fb.minPoint.y, fb.maxPoint.y]
    fx0, fx1, fy0, fy1 = min(xs) * 10, max(xs) * 10, min(ys) * 10, max(ys) * 10

    def tips(cx, cy, cz):
        return dict(front=math.degrees(math.atan2(cy - fy0, cz)), back=math.degrees(math.atan2(fy1 - cy, cz)),
                    side=math.degrees(math.atan2(min(cx - fx0, fx1 - cx), cz)))

    c = (cg.x * 10, cg.y * 10, cg.z * 10)
    empty = tips(*c)
    acc = [c[i] * m for i in range(3)]
    mt = m
    for (yf, F) in TIERS:
        for xc in XS:
            for i, v in enumerate((xc, yf + BL / 2 * C6, F - DROP / 2 + 15)):
                acc[i] += v * car_g
            mt += car_g
    loaded = tips(*(a / mt for a in acc))
    return empty, loaded


def run(_context: str):
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    doc.name = 'Hot Wheels Pit Lane v3'
    design = adsk.fusion.Design.cast(app.activeProduct)
    design.designType = adsk.fusion.DesignTypes.DirectDesignType
    root = design.rootComponent

    body = root.bRepBodies.add(build())
    body.name = 'Pit Lane v3'
    try:
        a = app.materialLibraries.itemByName('Fusion Appearance Library').appearances.itemByName('Plastic - Glossy (Red)')
        if a:
            body.appearance = a
    except Exception:
        pass

    fails = []

    def need(cond, msg):
        print(('PASS ' if cond else 'FAIL ') + msg)
        if not cond:
            fails.append(msg)

    bb = body.boundingBox
    size = [round((getattr(bb.maxPoint, k) - getattr(bb.minPoint, k)) * 10, 1) for k in 'xyz']
    print('PARAMS BL=%.1f BW=%.1f F1=%.1f F2=%.1f TD1=%.1f TD2=%.1f HOLLOW=%s' % (BL, BW, F1, F2, TD1, TD2, HOLLOW))
    print('SOLID_VOLUME_CM3 %.1f  AREA_CM2 %.1f' % (body.volume, body.area))
    need(body.isSolid and body.lumps.count == 1, 'single closed solid (lumps=%d)' % body.lumps.count)
    need(max(size) <= T_BED and abs(bb.minPoint.z) < 1e-6, 'size %s mm <= %g, sits on z=0' % (size, T_BED))

    rows, fins = measure_bays(body)
    for r in rows:
        L = [x for x in r['length'] if x is not None]
        Wd = [x for x in r['width'] if x is not None]
        tag = 'bay y=%.0f x=%.0f' % r['bay']
        need(len(L) == 3 and min(L) >= CAR_L_MAX + 3.0,
             '%s clear length %s mm >= car %.0f + 3' % (tag, [round(x, 1) if x is not None else None for x in r['length']], CAR_L_MAX))
        need(len(Wd) == 2 and min(Wd) >= CAR_W_MAX + 1.0,
             '%s clear width %s mm >= car %.0f + 1' % (tag, [round(x, 1) if x is not None else None for x in r['width']], CAR_W_MAX))
        need(r['floor'] is not None and r['floor'] >= MIN_FLOOR - 0.1,
             '%s floor under channel (rear) %.2f mm >= %.1f' % (tag, r['floor'] or -1, MIN_FLOOR))
        need(r['roof'] is not None and r['roof'] >= MIN_FLOOR - 0.1,
             '%s floor at centre (mid bay) %.2f mm >= %.1f' % (tag, r['roof'] or -1, MIN_FLOOR))
        need(r['stop_h'] is not None and r['stop_h'] >= FH - 1.0,
             '%s rear stop height %.2f mm >= %.0f' % (tag, r['stop_h'] or -1, FH - 1))
        need(r['stop_t'] >= 2.4, '%s rear stop thickness near top %.2f mm >= 2.4' % (tag, r['stop_t']))
        # stop-position control: the floor-level probe must find the stop at the DESIGNED bay length.
        # A vacuous probe (nothing found / passes through) or a misplaced stop fails this.
        L0 = r['length'][0]
        need(L0 is not None and abs(L0 - BL) <= 0.5,
             '%s stop found at %.2f mm, design %.1f (+-0.5)' % (tag, L0 if L0 is not None else -1, BL))
    for i, t in enumerate(fins):
        need(t is not None and t >= 2.0 and abs(t - FIN) <= 0.05,
             'divider %d thickness %.3f mm (design %.1f, min 2.0)' % (i + 1, t or -1, FIN))

    dn = downward_faces(body)
    worst = min(dn) if dn else 90.0
    need(worst >= T_OVERHANG, 'worst overhang %.1f deg from horizontal >= %g (no supports); %d downward faces' % (worst, T_OVERHANG, len(dn)))

    empty, loaded = stability(body)
    need(min(empty.values()) >= T_TIP and min(loaded.values()) >= T_TIP,
         'tip angles empty %s loaded %s >= %g deg' % ({k: round(v, 1) for k, v in empty.items()},
                                                      {k: round(v, 1) for k, v in loaded.items()}, T_TIP))

    if fails:
        raise RuntimeError('DESIGN CHECKS FAILED: ' + ' | '.join(fails))

    out = os.path.join(os.getenv('APPDATA'), 'Autodesk', 'Autodesk Fusion 360', 'API', 'Scripts',
                       'HotWheelsDisplay', 'pitlane_out')
    os.makedirs(out, exist_ok=True)
    em = design.exportManager
    o = em.createSTLExportOptions(body, os.path.join(out, 'PitLane_v3.stl'))
    o.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
    em.execute(o)
    em.execute(em.createC3MFExportOptions(body, os.path.join(out, 'PitLane_v3.3mf')))
    em.execute(em.createSTEPExportOptions(os.path.join(out, 'PitLane_v3.step'), root))
    print('EXPORTED', out)

    vp = app.activeViewport
    cam = vp.camera
    cam.isSmoothTransition = False
    cam.target = P(0, 0, 25)
    cam.eye = P(-300, -520, 380)
    cam.upVector = V(0, 0, 1)
    vp.camera = cam
    vp.fit()
