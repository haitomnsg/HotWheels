"""Hot Wheels 6-car display - three concept prototypes (Fusion 360 API script).

A  Pit Lane      - two stepped tiers of 3 bays, race numbers, checkered apron
B  Le Mans Grid  - 2x3 echelon grid, cars angled 30 deg, curved plinth
C  Hex Garage    - upright honeycomb of 6 cells around a GARAGE badge, leaning back 6 deg

All bays: 42 mm wide x 86 mm long, floor tilted 6 deg toward a rear stop,
two 1.5 mm wheel channels covering track widths 22-34 mm.
Units in this file are millimetres; Fusion's API works in cm (MM = 0.1).
"""
import adsk.core, adsk.fusion, traceback, math, os

OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out')
LOG = []
MM = 0.1

app = adsk.core.Application.get()
tbm = adsk.fusion.TemporaryBRepManager.get()

# ---- shared bay parameters (mm / deg) ----
BW, BL, FIN = 42.0, 86.0, 4.0     # bay inner width, bay length, fin wall
TILT = 6.0                        # floor slopes down toward rear stop
CH_IN, CH_OUT, CH_D = 6.0, 17.0, 1.5   # wheel channel |x| span and depth
POCKET_H = 40.0


def log(m):
    LOG.append(str(m))


def P(x, y, z):
    return adsk.core.Point3D.create(x * MM, y * MM, z * MM)


def V(x, y, z):
    return adsk.core.Vector3D.create(x, y, z)


class Frame:
    """Right-handed local frame: origin o (mm), unit axes u (x), v (y), w (z)."""

    def __init__(s, o, u, v, w):
        s.o, s.u, s.v, s.w = o, u, v, w

    def pt(s, x, y, z):
        return tuple(s.o[i] + x * s.u[i] + y * s.v[i] + z * s.w[i] for i in range(3))

    def moved(s, x, y, z):
        return Frame(s.pt(x, y, z), s.u, s.v, s.w)

    def tilted(s, deg):
        """Rotate about u. Positive deg: +v heads downward (floor descends toward +v)."""
        a = math.radians(deg)
        c, sn = math.cos(a), math.sin(a)
        v = tuple(c * s.v[i] - sn * s.w[i] for i in range(3))
        w = tuple(sn * s.v[i] + c * s.w[i] for i in range(3))
        return Frame(s.o, s.u, v, w)


def world(ox):
    return Frame((ox, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def fbox(f, x0, x1, y0, y1, z0, z1):
    c = f.pt((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)
    obb = adsk.core.OrientedBoundingBox3D.create(
        P(*c), V(*f.u), V(*f.v), (x1 - x0) * MM, (y1 - y0) * MM, (z1 - z0) * MM)
    return tbm.createBox(obb)


def U(a, b):
    tbm.booleanOperation(a, b, adsk.fusion.BooleanTypes.UnionBooleanType)


def D(a, b):
    tbm.booleanOperation(a, b, adsk.fusion.BooleanTypes.DifferenceBooleanType)


def I(a, b):
    tbm.booleanOperation(a, b, adsk.fusion.BooleanTypes.IntersectionBooleanType)


def hexprism(f, cx, cz, H, y0, y1):
    """Hex prism along f.v, flat top/bottom, flat-to-flat H, centred at (cx, cz)."""
    res = None
    for k in range(3):
        a = math.radians(60 * k)
        c, s = math.cos(a), math.sin(a)
        u = tuple(c * f.u[i] + s * f.w[i] for i in range(3))
        w = tuple(-s * f.u[i] + c * f.w[i] for i in range(3))
        b = fbox(Frame(f.pt(cx, 0, cz), u, f.v, w), -H, H, y0, y1, -H / 2, H / 2)
        if res is None:
            res = b
        else:
            I(res, b)
    return res


def bay_cut(target, f):
    """f: frame at front-centre of the bay floor, v toward rear, w up."""
    ft = f.tilted(TILT)
    D(target, fbox(ft, -BW / 2, BW / 2, -12, BL, 0, POCKET_H))
    for sg in (-1, 1):
        x0, x1 = sorted((sg * CH_IN, sg * CH_OUT))
        D(target, fbox(ft, x0, x1, 3, BL, -CH_D, 0.5))


def paint(body, names):
    for libname in ('Fusion Appearance Library', 'Fusion 360 Appearance Library'):
        try:
            lib = app.materialLibraries.itemByName(libname)
        except Exception:
            lib = None
        if not lib:
            continue
        for n in names:
            try:
                a = lib.appearances.itemByName(n)
                if a:
                    body.appearance = a
                    return
            except Exception:
                pass
    log('appearance not found for ' + body.name)


def engrave(root, bname, center, right, up, text, h, depth=0.8):
    """Cut `text` (cap height h mm) into the planar face of body `bname` at `center`."""
    try:
        body = root.bRepBodies.itemByName(bname)
        ents = root.findBRepUsingPoint(P(*center), adsk.fusion.BRepEntityTypes.BRepFaceEntityType, 0.01, False)
        face = None
        for k in range(ents.count if ents else 0):
            e = ents.item(k)
            if e.body.name == bname and isinstance(e.geometry, adsk.core.Plane):
                face = e
                break
        if face is None:
            log('  no face for "%s" at %s' % (text, center))
            return
        sk = root.sketches.add(face)
        sk.name = '%s txt %s' % (bname[:1], text)

        def mp(a, b):
            return sk.modelToSketchSpace(P(*[center[i] + a * right[i] + b * up[i] for i in range(3)]))

        c0, cr, cu = mp(0, 0), mp(10, 0), mp(0, 10)
        ang = math.atan2(cr.y - c0.y, cr.x - c0.x)
        upang = math.atan2(cu.y - c0.y, cu.x - c0.x)
        w = h * 0.85 * len(text) + h
        ti = sk.sketchTexts.createInput2(text, h * MM)
        p1 = adsk.core.Point3D.create(c0.x - w * MM / 2, c0.y - h * MM * 0.8, 0)
        p2 = adsk.core.Point3D.create(c0.x + w * MM / 2, c0.y + h * MM * 0.8, 0)
        ti.setAsMultiLine(p1, p2, adsk.core.HorizontalAlignments.CenterHorizontalAlignment,
                          adsk.core.VerticalAlignments.MiddleVerticalAlignment, 0)
        try:
            ti.fontName = 'Arial Black'
        except Exception:
            pass
        if abs(ang) > 0.01:
            try:
                ti.angle = ang
            except Exception as e:
                log('  angle set failed: %s' % e)
        st = sk.sketchTexts.add(ti)
        ex = root.features.extrudeFeatures
        v0 = body.volume
        done = False
        for d in (adsk.fusion.ExtentDirections.NegativeExtentDirection,
                  adsk.fusion.ExtentDirections.PositiveExtentDirection):
            try:
                ei = ex.createInput(st, adsk.fusion.FeatureOperations.CutFeatureOperation)
                ei.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(
                    adsk.core.ValueInput.createByReal(depth * MM)), d)
                ei.participantBodies = [body]
                ex.add(ei)
                body = root.bRepBodies.itemByName(bname)
                if abs(body.volume - v0) > 1e-6:
                    done = True
                    break
            except Exception:
                continue
        log('  "%s": sketch-x angle %.0f deg, up %.0f deg, cut=%s' %
            (text, math.degrees(ang), math.degrees(upang), done))
    except Exception:
        log('  engrave "%s" failed: %s' % (text, traceback.format_exc()))


def add_body(root, tb, name, colours):
    b = root.bRepBodies.add(tb)
    b.name = name
    paint(b, colours)
    return b


# ---------------------------------------------------------------- A: Pit Lane
def build_A(root, ox):
    name = 'A Pit Lane'
    W = world(ox)
    half, TD = 71.0, 96.0
    F1, T1, F2, T2 = 18.0, 34.0, 50.0, 66.0
    body = fbox(W, -half, half, -TD, 0, 0, T1)                  # front tier
    U(body, fbox(W, -half, half, 0, TD, 0, T2))                 # back tier
    U(body, fbox(W, -half, half, TD - 6, TD, T2 - 1, T2 + 20))  # header sign
    U(body, fbox(W, -half, half, -TD - 12, -TD + 0.5, 0, 6))    # apron
    xs = [-(BW + FIN), 0.0, BW + FIN]
    for (yf, F) in ((-TD, F1), (0.0, F2)):
        D(body, fbox(W.moved(0, yf, F + 6).tilted(-9), -150, 150, -30, 66, 0, 100))  # sloped fin tops
        for xc in xs:
            bay_cut(body, W.moved(xc, yf, F))
    n, sq = 24, 2 * half / 24                                    # checkered apron
    for r, (y0, y1) in enumerate(((-TD - 12, -TD - 6), (-TD - 6, -TD))):
        for i in range(n):
            if (i + r) % 2 == 0:
                D(body, fbox(W, -half + i * sq, -half + (i + 1) * sq, y0, y1, 5.0, 7.0))
    add_body(root, body, name, ['Plastic - Glossy (Red)', 'Paint - Enamel Glossy (Red)', 'Plastic - Matte (Red)'])
    X, Z = (1, 0, 0), (0, 0, 1)
    for i, xc in enumerate(xs):
        engrave(root, name, (ox + xc, -TD, 12.0), X, Z, str(i + 1), 8)
        engrave(root, name, (ox + xc, 0.0, 42.0), X, Z, str(i + 4), 10)
    engrave(root, name, (ox, TD - 6, 76.0), X, Z, 'PIT LANE', 10)


# ------------------------------------------------------------ B: Le Mans Grid
def build_B(root, ox):
    name = 'B Le Mans Grid'
    W = world(ox)
    al = math.radians(30)
    u = (math.cos(al), -math.sin(al), 0.0)
    v = (math.sin(al), math.cos(al), 0.0)
    w = (0.0, 0.0, 1.0)
    yf1 = -100.0
    yf2 = yf1 + 103.0
    xfs = [-85.0, -24.0, 37.0]
    rows = ((yf1, 18.0, 34.0), (yf2, 50.0, 66.0))
    body = None
    for (yf, F, T) in rows:
        for xf in xfs:
            b = fbox(Frame((ox + xf, yf, 0.0), u, v, w), -28, 28, 0, 96, 0, T)
            if body is None:
                body = b
            else:
                U(body, b)
    pl = fbox(W, -118, 118, yf1 - 30, yf1 + 214, 0, 6)
    I(pl, tbm.createCylinderOrCone(P(ox, yf1 + 260, -1), 290 * MM, P(ox, yf1 + 260, 7), 290 * MM))
    U(body, pl)
    for (yf, F, T) in rows:
        D(body, fbox(W.moved(0, yf, F + 6).tilted(-9), -150, 150, -40, 66, 0, 100))
        for xf in xfs:
            bay_cut(body, Frame((ox + xf, yf, F), u, v, w))
    add_body(root, body, name, ['Plastic - Glossy (Blue)', 'Paint - Enamel Glossy (Blue)', 'Plastic - Matte (Blue)'])
    k = 1
    for (yf, F, T), (zc, h) in zip(rows, ((12.0, 8), (42.0, 10))):
        for xf in xfs:
            engrave(root, name, (ox + xf, yf, zc), u, w, str(k), h)
            k += 1


# -------------------------------------------------------------- C: Hex Garage
def build_C(root, ox):
    name = 'C Hex Garage'
    W = world(ox)
    Hc, Ho = 64.0, 68.0
    So = Ho / math.sqrt(3)
    hp, vp = 1.5 * So, Ho
    zb = 12.0
    zc = zb + Ho / 2 + Ho
    cells = [(0, zc - vp), (0, zc + vp), (-hp, zc - vp / 2), (hp, zc - vp / 2),
             (-hp, zc + vp / 2), (hp, zc + vp / 2)]
    DEP = 94.0
    body = hexprism(W, 0, zc, Ho, 0, DEP)
    for (cx, cz) in cells:
        U(body, hexprism(W, cx, cz, Ho, 0, DEP))
    U(body, fbox(W, -So / 2, So / 2, 0, DEP, -25, zb + 0.5))                     # centre leg
    for s in (-1, 1):
        x0, x1 = sorted((s * (hp - So / 2), s * (hp + So / 2)))
        U(body, fbox(W, x0, x1, 0, DEP, -25, zc - vp / 2 - Ho / 2 + 0.5))         # side legs
    for (cx, cz) in cells:
        D(body, hexprism(W, cx, cz, Hc, -1, DEP - 4))                            # car cells, 4 mm back wall
    D(body, hexprism(W, 0, zc, Hc, 8, DEP + 1))                                  # hollow badge from behind
    a = math.radians(-6)                                                         # lean back 6 deg
    m = adsk.core.Matrix3D.create()
    m.setToRotation(a, V(1, 0, 0), P(ox, 0, 0))
    tbm.transform(body, m)
    D(body, fbox(W, -200, 200, -60, 200, -100, 0))
    U(body, fbox(W, -105, 105, -14, 106, 0, 5))                                  # plinth
    add_body(root, body, name, ['Plastic - Matte (Black)', 'Plastic - Glossy (Black)', 'Paint - Enamel Glossy (Black)'])
    sa, ca = math.sin(a), math.cos(a)
    centre = (ox, -zc * sa, zc * ca)
    up = (0.0, -sa, ca)
    engrave(root, name, centre, (1, 0, 0), up, 'GARAGE', 9)


# ------------------------------------------------------------------- driver
def report(root, name):
    b = root.bRepBodies.itemByName(name)
    if not b:
        log('%s: MISSING' % name)
        return
    bb = b.boundingBox
    dx = (bb.maxPoint.x - bb.minPoint.x) * 10
    dy = (bb.maxPoint.y - bb.minPoint.y) * 10
    dz = (bb.maxPoint.z - bb.minPoint.z) * 10
    vol = b.volume  # cm^3
    log('%s: %.1f x %.1f x %.1f mm, solid volume %.0f cm3 (%.0f g if 100%% PLA), zmin %.2f mm, solid=%s'
        % (name, dx, dy, dz, vol, vol * 1.24, bb.minPoint.z * 10, b.isSolid))


def snap(vp, root, show, fname, ox):
    for b in root.bRepBodies:
        b.isLightBulbOn = (show is None or b.name == show)
    cam = vp.camera
    cam.isSmoothTransition = False
    cam.target = P(ox, 0, 50)
    cam.eye = P(ox - 450, -700, 520)
    cam.upVector = V(0, 0, 1)
    cam.isFitView = True
    vp.camera = cam
    vp.fit()
    adsk.doEvents()
    vp.saveAsImageFile(os.path.join(OUT_DIR, fname), 1600, 1000)


def run(context):
    try:
        os.makedirs(OUT_DIR, exist_ok=True)
        for k in range(app.documents.count - 1, -1, -1):   # replace a previous run's concept tab
            d = app.documents.item(k)
            if d.name.startswith('Hot Wheels Display - Concepts') and not d.isSaved:
                d.close(False)
        doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        doc.name = 'Hot Wheels Display - Concepts'
        design = adsk.fusion.Design.cast(app.activeProduct)
        design.designType = adsk.fusion.DesignTypes.DirectDesignType
        root = design.rootComponent
        specs = (('A Pit Lane', build_A, -280.0), ('B Le Mans Grid', build_B, 0.0), ('C Hex Garage', build_C, 280.0))
        for nm, fn, ox in specs:
            log('== building %s' % nm)
            try:
                fn(root, ox)
            except Exception:
                log(traceback.format_exc())
            report(root, nm)
        vp = app.activeViewport
        try:
            snap(vp, root, None, 'all_concepts.png', 0)
            for nm, fn, ox in specs:
                snap(vp, root, nm, nm.split()[0] + '_concept.png', ox)
            snap(vp, root, None, 'all_concepts.png', 0)
        except Exception:
            log('snap failed: ' + traceback.format_exc())
        em = design.exportManager
        for nm, fn, ox in specs:
            b = root.bRepBodies.itemByName(nm)
            if b:
                try:
                    o = em.createSTLExportOptions(b, os.path.join(OUT_DIR, nm.replace(' ', '_') + '.stl'))
                    o.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementMedium
                    em.execute(o)
                except Exception:
                    log('stl export failed %s: %s' % (nm, traceback.format_exc()))
        log('DONE')
    except Exception:
        log('FATAL ' + traceback.format_exc())
    finally:
        try:
            with open(os.path.join(OUT_DIR, 'build_log.txt'), 'w') as f:
                f.write('\n'.join(LOG))
        except Exception:
            pass
