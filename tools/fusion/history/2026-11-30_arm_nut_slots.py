"""arm-left + arm-right: move the clamp-nut slot to exactly 11.200-13.200 mm from
the arm's outer (x-min) face.

The API can't move faces, so each arm gets a thin "Nut slot shift (fill)" Join on
one side of the 2 mm slot (leaving the screw hole open) and a "Nut slot shift
(cut)" on the other. arm-left moved +0.047 mm, arm-right -0.00154 mm. Every step
is checked against the volume it should add/remove and reverted on a mismatch.

The script also tries a "Ring trim" cut on arm-right; in this run that part hit
its own volume check and reverted itself. The ring was removed by the next script
(2026-11-30_arm_right_ring_trim.py).

Run on 2026-11-30 20:41 UTC against "Ropener 1.4.0".
One-time build recovered from the session transcript; re-running it on a model
that already has this change may duplicate or fail.
"""
import adsk.core, adsk.fusion, math

TARGET_U = 1.12   # cm: nut slot lower wall, 11.2 mm from the arm's x-min face
SLOT_W = 0.2      # cm: nut slot thickness (2.0 mm)
JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
CUT = adsk.fusion.FeatureOperations.CutFeatureOperation

def tiny(body):
    return [f for f in body.faces if f.area < 0.005]

def nut_faces(body):
    out = []
    for f in body.faces:
        g = f.geometry
        if isinstance(g, adsk.core.Plane) and abs(abs(g.normal.x)-1) < 1e-6:
            fb = f.boundingBox
            if abs(fb.minPoint.y*10 + 11.8806) < 0.01 and abs(fb.maxPoint.y*10 + 6.1806) < 0.01:
                out.append(f)
    return sorted(out, key=lambda f: f.pointOnFace.x)

def screw_segments(body):
    return [f for f in body.faces if isinstance(f.geometry, adsk.core.Cylinder) and abs(abs(f.geometry.axis.x)-1) < 1e-6 and abs(f.geometry.origin.y*10 + 9.03061) < 0.01]

def slab(comp, body, x0, x1, rect, hole, op, name):
    ymin, ymax, zmin, zmax = rect
    sk = comp.sketches.addWithoutEdges(comp.yZConstructionPlane)
    sk.name = name
    P = lambda y, z: sk.modelToSketchSpace(adsk.core.Point3D.create(0, y, z))
    sk.sketchCurves.sketchLines.addTwoPointRectangle(P(ymin, zmin), P(ymax, zmax))
    if hole:
        yc, zc, r = hole
        sk.sketchCurves.sketchCircles.addByCenterRadius(P(yc, zc), r)
    prof = None
    for p in sk.profiles:
        if hole is None or p.profileLoops.count == 2:
            prof = p
    ei = comp.features.extrudeFeatures.createInput(prof, op)
    ei.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(x0))
    ei.setDistanceExtent(False, adsk.core.ValueInput.createByReal(x1 - x0))
    ei.participantBodies = [body]
    ext = comp.features.extrudeFeatures.add(ei)
    ext.name = name
    sk.isVisible = False
    return sk, ext

def fix_nut(comp, label):
    body = comp.bRepBodies.item(0)
    xmin = body.boundingBox.minPoint.x
    nf = nut_faces(body)
    if len(nf) != 2:
        print(label, 'ABORT nut faces', len(nf)); return False
    x_lo, x_hi = nf[0].pointOnFace.x, nf[1].pointOnFace.x
    fb = nf[0].boundingBox
    rect = (fb.minPoint.y, fb.maxPoint.y, fb.minPoint.z, fb.maxPoint.z)
    segs = screw_segments(body)
    lo_seg = [s for s in segs if abs(s.boundingBox.maxPoint.x - x_lo) < 1e-6]
    hi_seg = [s for s in segs if abs(s.boundingBox.minPoint.x - x_hi) < 1e-6]
    if not lo_seg or not hi_seg:
        print(label, 'ABORT screw segments'); return False
    gl, gh = lo_seg[0].geometry, hi_seg[0].geometry
    hole_lo = (gl.origin.y, gl.origin.z, gl.radius)
    hole_hi = (gh.origin.y, gh.origin.z, gh.radius)
    target = xmin + TARGET_U
    delta = target - x_lo
    A = (rect[1]-rect[0]) * (rect[3]-rect[2])
    print('%s: nut slot u %.5f..%.5f mm -> %.5f..%.5f  (shift %+.5f mm)  rect y %.5f..%.5f z %.5f..%.5f  holes lo d%.3f hi d%.3f' % (label, (x_lo-xmin)*10, (x_hi-xmin)*10, TARGET_U*10, (TARGET_U+SLOT_W)*10, delta*10, rect[0]*10, rect[1]*10, rect[2]*10, rect[3]*10, gl.radius*20, gh.radius*20))
    if abs(delta) < 1e-7:
        print(label, 'already there'); return True
    t = abs(delta)
    if delta > 0:
        ops = [(x_lo, x_lo + delta, hole_lo, JOIN, +t*(A - math.pi*hole_lo[2]**2), 'Nut slot shift (fill)'),
               (x_hi, x_hi + delta, None, CUT, -t*(A - math.pi*hole_hi[2]**2), 'Nut slot shift (cut)')]
    else:
        ops = [(x_lo + delta, x_lo, None, CUT, -t*(A - math.pi*hole_lo[2]**2), 'Nut slot shift (cut)'),
               (x_hi + delta, x_hi, hole_hi, JOIN, +t*(A - math.pi*hole_hi[2]**2), 'Nut slot shift (fill)')]
    made = []
    for x0, x1, hole, op, expect, name in ops:
        v0 = comp.bRepBodies.item(0).volume
        sk, ext = slab(comp, comp.bRepBodies.item(0), x0, x1, rect, hole, op, name)
        made.append((sk, ext))
        dv = comp.bRepBodies.item(0).volume - v0
        ok = ext.healthState == 0 and comp.bRepBodies.count == 1 and abs(dv - expect) <= abs(expect)*0.02 + 1e-9
        print('   %s: dV %.6f mm3 expected %.6f  health %s  %s' % (name, dv*1000, expect*1000, ext.healthState, 'OK' if ok else 'MISMATCH'))
        if not ok:
            for s, e in reversed(made):
                e.deleteMe(); s.deleteMe()
            print('   reverted', label); return False
    return True

def run(_context: str):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    comps = {o.component.name: o.component for o in root.occurrences if o.component.name in ('arm-left', 'arm-right')}
    print('timeline before', design.timeline.count)
    for nm in ('arm-left', 'arm-right'):
        fix_nut(comps[nm], nm)
    # ring on arm-right's outer face around the screw hole
    comp = comps['arm-right']
    body = comp.bRepBodies.item(0)
    big = max([f for f in body.faces if isinstance(f.geometry, adsk.core.Plane) and f.geometry.normal.x > 0.999 or (isinstance(f.geometry, adsk.core.Plane) and f.geometry.normal.x < -0.999)], key=lambda f: f.pointOnFace.x if f.area > 0.05 else -1e9)
    x_face = big.pointOnFace.x
    ring = [f for f in tiny(body)]
    print('arm-right: outer face x %.5f mm, bbox max x %.5f mm, tiny faces %d' % (x_face*10, body.boundingBox.maxPoint.x*10, len(ring)))
    if body.boundingBox.maxPoint.x - x_face > 1e-7:
        seg = [s for s in screw_segments(body) if s.boundingBox.maxPoint.x > x_face - 1e-7]
        g = seg[0].geometry
        v0 = body.volume
        sk = comp.sketches.addWithoutEdges(comp.yZConstructionPlane)
        sk.name = 'Ring trim'
        P = lambda y, z: sk.modelToSketchSpace(adsk.core.Point3D.create(0, y, z))
        sk.sketchCurves.sketchCircles.addByCenterRadius(P(g.origin.y, g.origin.z), 0.15)
        ei = comp.features.extrudeFeatures.createInput(sk.profiles.item(0), CUT)
        ei.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(x_face))
        ei.setDistanceExtent(False, adsk.core.ValueInput.createByReal(0.001))
        ei.participantBodies = [body]
        ext = comp.features.extrudeFeatures.add(ei)
        ext.name = 'Ring trim'
        sk.isVisible = False
        body = comp.bRepBodies.item(0)
        dv = body.volume - v0
        ok = ext.healthState == 0 and abs(body.boundingBox.maxPoint.x - x_face) < 1e-7 and len(tiny(body)) == 0 and -1e-5 < dv*1000 < 0
        print('   ring trim: dV %.7f mm3, bbox max x %.5f, tiny %d, %s' % (dv*1000, body.boundingBox.maxPoint.x*10, len(tiny(body)), 'OK' if ok else 'MISMATCH'))
        if not ok:
            ext.deleteMe(); sk.deleteMe(); print('   ring trim reverted')
    print('timeline after', design.timeline.count)
