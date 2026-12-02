"""Rebuild the zip ties in the Ropener Fusion model as taut straps.

Run inside Fusion (Fusion MCP script, or Utilities > Scripts and Add-Ins) with
"Ropener 1.4.0" active. Each tie is a flat strap whose inner face is the convex
hull of the parts it wraps, so every run between contact points is straight,
the way a tightened zip tie sits. The parts are measured from the model
(plane sections across the strap width), so the ties follow the parts if they
move or change. Re-running deletes and rebuilds everything in the tie
components listed in TIES.

Set DRY_RUN = True to only print what each tie would wrap, or CHECK_ONLY = True
to only report clashes. A full rebuild can outlast the Fusion MCP's wait (the
model recomputes after each delete/extrude); it still finishes, so follow up
with a CHECK_ONLY run.
"""
import adsk.core, adsk.fusion, math, json, os, tempfile

DRY_RUN = False
CHECK_ONLY = False
T = 1.0              # strap thickness (mm)
W = 2.5              # strap width (mm)
GAP = 0.05           # clearance between strap and parts (mm)
HEAD = (4.0, 3.8, 3.0)   # head length along the strap, width, height (mm)
APPEARANCE = 'Plastic - Glossy (Black)'

# axis/at: the strap's mid-plane (model axis normal to it, position in mm).
# In-plane coordinates (u, v): axis 'x' -> (z, y); axis 'y' -> (z, x).
# wrap: occurrence fullPathName endings whose sections the strap goes around;
# window (u0, u1, v0, v1): only section edges fully inside it are wrapped.
# head: in-plane point; the head sits on the straight run nearest to it.
TIES = [
    {'comp': 'zip-ties', 'strap': 'strap elbow', 'head_name': 'head elbow', 'axis': 'x', 'at': 18.3,
     'wrap': ('rope-elbow-top (1):1', 'wall-hook-top:2', 'wall-hook-bottom:2'),
     'window': (494.0, 541.0, 79.0, 95.0), 'head': (501.0, 95.0)},
    {'comp': 'zip-ties', 'strap': 'strap pulley', 'head_name': 'head pulley', 'axis': 'x', 'at': 18.3,
     'wrap': ('end-pulley-top:1', 'end-pulley-bottom:1', 'wall-hook-top:1', 'wall-hook-bottom:1'),
     'window': (-409.0, -386.0, 78.0, 97.0), 'head': (-392.5, 96.0)},
    {'comp': 'ring-zip-ties', 'strap': 'ring strap left', 'head_name': 'ring zip head left', 'axis': 'y', 'at': 74.9,
     'wrap': ('carriage-bottom-left :1', 'ring:1'),
     'window': (40.5, 48.5, 0.0, 30.0), 'head': (44.4, 30.0)},
    {'comp': 'ring-zip-ties', 'strap': 'ring strap right', 'head_name': 'ring zip head right', 'axis': 'y', 'at': 74.9,
     'wrap': ('carriage-bottom-right:1', 'ring:2'),
     'window': (83.5, 91.5, 0.0, 30.0), 'head': (87.4, 30.0)},
]
DEBUG = os.path.join(tempfile.gettempdir(), 'ropener_zip_ties_debug.json')


def to_uv(p, axis):
    return (p.z * 10, p.y * 10) if axis == 'x' else (p.z * 10, p.x * 10)


def to_model(u, v, axis, at):
    if axis == 'x':
        return adsk.core.Point3D.create(at / 10, v / 10, u / 10)
    return adsk.core.Point3D.create(v / 10, at / 10, u / 10)


def circle3(a, b, c):
    ax, ay = a; bx, by = b; cx, cy = c
    d = 2 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    if abs(d) < 1e-9:
        return None
    ux = ((ax*ax + ay*ay) * (by - cy) + (bx*bx + by*by) * (cy - ay) + (cx*cx + cy*cy) * (ay - by)) / d
    uy = ((ax*ax + ay*ay) * (cx - bx) + (bx*bx + by*by) * (ax - cx) + (cx*cx + cy*cy) * (bx - ax)) / d
    return (ux, uy)


def supports_for(tie, root, tbm):
    """Section the wrapped parts across the strap width; return circle supports
    [(center, radius)] (radius 0 = sharp corner) and tagged sample points."""
    u0, u1, v0, v1 = tie['window']
    inside = lambda q: u0 <= q[0] <= u1 and v0 <= q[1] <= v1
    circles, points = [], []
    for off in (-W / 2, 0.0, W / 2):
        at = tie['at'] + off
        normal = adsk.core.Vector3D.create(1, 0, 0) if tie['axis'] == 'x' else adsk.core.Vector3D.create(0, 1, 0)
        plane = adsk.core.Plane.create(to_model(0, 0, tie['axis'], at), normal)
        for o in root.allOccurrences:
            if not o.fullPathName.endswith(tie['wrap']):
                continue
            for b in o.bRepBodies:
                try:
                    w = tbm.planeIntersection(tbm.copy(b), plane)
                except Exception:
                    continue      # bodies the plane misses can raise instead of returning None
                if not w:
                    continue
                for e in w.edges:
                    ev = e.geometry.evaluator
                    _, s0, s1 = ev.getParameterExtents()
                    n = 1 if isinstance(e.geometry, adsk.core.Line3D) else 48
                    pts = [to_uv(ev.getPointAtParameter(s0 + (s1 - s0) * i / n)[1], tie['axis']) for i in range(n + 1)]
                    if not all(inside(q) for q in pts):
                        continue
                    if n == 1:
                        points += pts
                        continue
                    closed = math.dist(pts[0], pts[-1]) < 1e-4
                    c = ((min(q[0] for q in pts) + max(q[0] for q in pts)) / 2, (min(q[1] for q in pts) + max(q[1] for q in pts)) / 2) if closed \
                        else circle3(pts[0], pts[n // 2], pts[-1])
                    if c is None:
                        points += [pts[0], pts[-1]]
                        continue
                    circles.append([c, max(math.dist(c, q) for q in pts), pts])
    # merge the same curved edge seen in the three planes into one enclosing circle
    merged = []
    for c, r, pts in circles:
        for m in merged:
            if math.dist(m['cs'][0], c) < 0.6 and abs(m['r0'] - r) < 0.3:
                m['cs'].append(c); m['rs'].append(r); m['pts'] += pts
                break
        else:
            merged.append({'cs': [c], 'rs': [r], 'r0': r, 'pts': list(pts)})
    sup, samples = [], []
    for m in merged:
        cu = (min(c[0] for c in m['cs']) + max(c[0] for c in m['cs'])) / 2
        cv = (min(c[1] for c in m['cs']) + max(c[1] for c in m['cs'])) / 2
        r = max(math.dist((cu, cv), q) for q in m['pts'])
        sup.append(((cu, cv), r))
        samples += [(q, len(sup) - 1) for q in m['pts']]
    for q in points:
        # skip repeats and corners that lie on a fillet circle already wrapped
        if not any(math.dist(q, s[0]) < s[1] + 0.01 for s in sup):
            sup.append((q, 0.0))
            samples.append((q, len(sup) - 1))
    return sup, samples


def hull_supports(samples):
    """Convex hull (CCW) of tagged samples, compressed to the cyclic support order."""
    pts = sorted(set((round(q[0], 4), round(q[1], 4), i) for q, i in samples))
    pts = [((u, v), i) for u, v, i in pts]
    # a point closer than 0.005 mm to the line through its neighbours counts as collinear
    turn = lambda o, a, b: ((a[0][0] - o[0][0]) * (b[0][1] - o[0][1]) - (a[0][1] - o[0][1]) * (b[0][0] - o[0][0])) / max(math.dist(o[0], b[0]), 1e-9)
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and turn(lower[-2], lower[-1], p) <= 0.005:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and turn(upper[-2], upper[-1], p) <= 0.005:
            upper.pop()
        upper.append(p)
    ids = [s[1] for s in lower[:-1] + upper[:-1]]
    order = []
    for i in ids:
        if not order or order[-1] != i:
            order.append(i)
    while len(order) > 1 and order[0] == order[-1]:
        order.pop()
    return order


def tangent_normals(C, R):
    normals = []
    for i in range(len(C)):
        j = (i + 1) % len(C)
        dx, dy = C[j][0] - C[i][0], C[j][1] - C[i][1]
        L = math.hypot(dx, dy)
        s = (R[i] - R[j]) / L
        k = math.sqrt(max(0.0, 1 - s * s))
        normals.append((k * dy / L + s * dx / L, -k * dx / L + s * dy / L))
    return normals


def contour(sup, order, d):
    """Offset hull at distance d: list of ('line', a, b) / ('arc', a, mid, b) in CCW order."""
    order = list(order)
    while True:
        # a support the tangent lines turn back around (> 180 deg) sits inside the hull: drop it
        C = [sup[i][0] for i in order]
        R = [sup[i][1] + d for i in order]
        normals = tangent_normals(C, R)
        sweeps = [(math.atan2(normals[(i + 1) % len(C)][1], normals[(i + 1) % len(C)][0]) - math.atan2(normals[i][1], normals[i][0])) % (2 * math.pi)
                  for i in range(len(C))]
        bad = [i for i, s in enumerate(sweeps) if s > math.pi]
        if not bad:
            break
        order.pop((bad[0] + 1) % len(order))
    n = len(order)
    pieces = []
    for i in range(n):
        j = (i + 1) % n
        nx, ny = normals[i]
        a = (C[i][0] + R[i] * nx, C[i][1] + R[i] * ny)
        b = (C[j][0] + R[j] * nx, C[j][1] + R[j] * ny)
        pieces.append(['line', a, b, i])
        n2 = normals[j]
        t0, t1 = math.atan2(ny, nx), math.atan2(n2[1], n2[0])
        sweep = (t1 - t0) % (2 * math.pi)
        e = (C[j][0] + R[j] * n2[0], C[j][1] + R[j] * n2[1])
        if sweep * R[j] < 0.01:
            pieces[-1][2] = e          # negligible bend: run straight on
        else:
            tm = t0 + sweep / 2
            pieces.append(['arc', b, (C[j][0] + R[j] * math.cos(tm), C[j][1] + R[j] * math.sin(tm)), e])
    return pieces


def draw(sk, pieces, tie):
    P = lambda q: sk.modelToSketchSpace(to_model(q[0], q[1], tie['axis'], 0.0))
    first = sk.sketchPoints.add(P(pieces[0][1]))
    cur = first
    for k, pc in enumerate(pieces):
        end = first if k == len(pieces) - 1 else sk.sketchPoints.add(P(pc[-1] if pc[0] == 'arc' else pc[2]))
        if pc[0] == 'line':
            sk.sketchCurves.sketchLines.addByTwoPoints(cur, end)
        else:
            sk.sketchCurves.sketchArcs.addByThreePoints(cur, P(pc[2]), end)
        cur = end


def extrude(comp, sk, prof, tie, width, name, ap):
    """Extrude `prof` `width` mm centred on the strap mid-plane."""
    nrm = sk.xDirection.crossProduct(sk.yDirection)
    sign = nrm.x if tie['axis'] == 'x' else nrm.y
    for flip in (1, -1):
        ei = comp.features.extrudeFeatures.createInput(prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        ei.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal((flip * sign * tie['at'] - width / 2) / 10))
        ei.setDistanceExtent(False, adsk.core.ValueInput.createByReal(width / 10))
        f = comp.features.extrudeFeatures.add(ei)
        b = f.bodies.item(0)
        bb = b.boundingBox
        mid = (bb.minPoint.x + bb.maxPoint.x) * 5 if tie['axis'] == 'x' else (bb.minPoint.y + bb.maxPoint.y) * 5
        if abs(mid - tie['at']) < 0.05:
            b.name = name
            b.appearance = ap
            return b
        f.deleteMe()
    raise RuntimeError('could not place extrude for ' + name)


def run(_context: str):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    tbm = adsk.fusion.TemporaryBRepManager.get()
    comps = {}
    for o in root.allOccurrences:
        if o.component.name in {t['comp'] for t in TIES}:
            comps[o.component.name] = (o, o.component)
    if CHECK_ONLY:
        clash_check(design, root, [o for o, c in comps.values()])
        return
    plan, debug = [], {}
    for tie in TIES:
        sup, samples = supports_for(tie, root, tbm)
        order = hull_supports(samples)
        plan.append((tie, sup, order))
        debug[tie['strap']] = {'sup': sup, 'samples': samples, 'order': order}
        json.dump(debug, open(DEBUG, 'w'))
        debug[tie['strap']].update(inner=contour(sup, order, GAP), outer=contour(sup, order, GAP + T))
        print('%s: wraps %s' % (tie['strap'], ', '.join('(%.2f, %.2f) r%.2f' % (sup[i][0][0], sup[i][0][1], sup[i][1]) for i in order)))
    json.dump(debug, open(DEBUG, 'w'))
    if DRY_RUN:
        print('dry run, debug contours in', DEBUG)
        return
    lib = [l for l in app.materialLibraries if l.name == 'Fusion Appearance Library'][0]
    ap = design.appearances.itemByName(APPEARANCE) or design.appearances.addByCopy(lib.appearances.itemByName(APPEARANCE), APPEARANCE)
    for name, (occ, comp) in comps.items():
        for coll in (comp.features.extrudeFeatures, comp.features.pipeFeatures):
            for f in reversed([coll.item(i) for i in range(coll.count)]):
                f.deleteMe()
        for s in reversed([comp.sketches.item(i) for i in range(comp.sketches.count)]):
            s.deleteMe()
        for b in list(comp.bRepBodies):
            b.deleteMe()
    for tie, sup, order in plan:
        occ, comp = comps[tie['comp']]
        plane = comp.yZConstructionPlane if tie['axis'] == 'x' else comp.xZConstructionPlane
        sk = comp.sketches.addWithoutEdges(plane)
        sk.name = 'zip tie ' + tie['strap']
        inner, outer = contour(sup, order, GAP), contour(sup, order, GAP + T)
        draw(sk, inner, tie)
        draw(sk, outer, tie)
        prof = [p for p in sk.profiles if p.profileLoops.count == 2][0]
        extrude(comp, sk, prof, tie, W, tie['strap'], ap)
        sk.isVisible = False
        # head: on the straight run nearest the requested point, sitting on the part side of the strap
        hu, hv = tie['head']
        best = None
        for pc in inner:
            if pc[0] != 'line':
                continue
            a, b = pc[1], pc[2]
            L = math.dist(a, b)
            e = ((b[0] - a[0]) / L, (b[1] - a[1]) / L)
            s = max(min(HEAD[0] / 2, L / 2), min(max(L - HEAD[0] / 2, L / 2), (hu - a[0]) * e[0] + (hv - a[1]) * e[1]))
            c = (a[0] + e[0] * s, a[1] + e[1] * s)
            dist = math.dist(c, (hu, hv))
            if best is None or dist < best[0]:
                best = (dist, c, e)
        _, c, e = best
        n = (e[1], -e[0])
        corners = [(c[0] + e[0] * x + n[0] * y, c[1] + e[1] * x + n[1] * y)
                   for x, y in ((-HEAD[0] / 2, 0), (HEAD[0] / 2, 0), (HEAD[0] / 2, HEAD[2]), (-HEAD[0] / 2, HEAD[2]))]
        hs = comp.sketches.addWithoutEdges(plane)
        hs.name = 'zip tie ' + tie['head_name']
        draw(hs, [['line', corners[i], corners[(i + 1) % 4]] for i in range(4)], tie)
        extrude(comp, hs, hs.profiles.item(0), tie, HEAD[1], tie['head_name'], ap)
        hs.isVisible = False
    clash_check(design, root, [o for o, c in comps.values()])


def clash_check(design, root, occs):
    """Report overlaps between each tie body and the visible parts within its bounding box."""
    names = {o.component.name for o in occs}
    for occ in occs:
        for tb in occ.bRepBodies:
            coll = adsk.core.ObjectCollection.create()
            coll.add(tb)
            near = []
            for o in root.allOccurrences:
                if o.component.name in names or not o.isVisible or o.childOccurrences.count:
                    continue
                for b in o.bRepBodies:
                    if b.isVisible and b.boundingBox.intersects(tb.boundingBox):
                        coll.add(b)
                        near.append(o.name)
            ii = design.createInterferenceInput(coll)
            ii.areCoincidentFacesIncluded = False
            hits = []
            for x in design.analyzeInterference(ii):
                if tb in (x.entityOne, x.entityTwo):
                    other = x.entityTwo if x.entityOne == tb else x.entityOne
                    hits.append('%s/%s %.3f mm3' % (other.assemblyContext.name if other.assemblyContext else '?', other.name, x.interferenceBody.volume * 1000))
            print('%-20s near %s | clashes: %s' % (tb.name, sorted(set(near)), hits or 'none'))
