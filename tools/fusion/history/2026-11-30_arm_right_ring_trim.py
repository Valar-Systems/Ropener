"""arm-right: remove the 0.002 mm-thick ring standing proud of the outer face
around the clamp-screw hole.

Adds a 0.01 mm "Ring trim" cut (3 mm circle at the screw hole, starting at the
outer face), so arm-right is exactly 19.700 mm thick like arm-left. Verifies the
removed volume and reverts on a mismatch.

Run on 2026-11-30 20:42 UTC against "Ropener 1.4.0".
One-time build recovered from the session transcript; re-running it on a model
that already has this change may duplicate or fail.
"""
import adsk.core, adsk.fusion, math

def tiny(body):
    return [f for f in body.faces if f.area < 0.005]

def run(_context: str):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    comp = [o.component for o in root.occurrences if o.component.name == 'arm-right'][0]
    body = comp.bRepBodies.item(0)
    big = max([f for f in body.faces if isinstance(f.geometry, adsk.core.Plane) and abs(abs(f.geometry.normal.x)-1) < 1e-6 and f.area > 0.05], key=lambda f: f.pointOnFace.x)
    x_face = big.pointOnFace.x
    if body.boundingBox.maxPoint.x - x_face < 1e-7:
        print('no ring'); return
    seg = [s for s in body.faces if isinstance(s.geometry, adsk.core.Cylinder) and abs(abs(s.geometry.axis.x)-1) < 1e-6 and abs(s.geometry.origin.y*10 + 9.03061) < 0.01 and s.boundingBox.maxPoint.x > x_face - 1e-7]
    g = seg[0].geometry
    v0 = body.volume
    ring_expect = (body.boundingBox.maxPoint.x - x_face) * math.pi * ((0.14)**2 - (0.13)**2)
    sk = comp.sketches.addWithoutEdges(comp.yZConstructionPlane)
    sk.name = 'Ring trim'
    P = lambda y, z: sk.modelToSketchSpace(adsk.core.Point3D.create(0, y, z))
    sk.sketchCurves.sketchCircles.addByCenterRadius(P(g.origin.y, g.origin.z), 0.15)
    ei = comp.features.extrudeFeatures.createInput(sk.profiles.item(0), adsk.fusion.FeatureOperations.CutFeatureOperation)
    ei.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(x_face))
    ei.setDistanceExtent(False, adsk.core.ValueInput.createByReal(0.001))
    ei.participantBodies = [body]
    ext = comp.features.extrudeFeatures.add(ei)
    ext.name = 'Ring trim'
    sk.isVisible = False
    body = comp.bRepBodies.item(0)
    dv = body.volume - v0
    ok = ext.healthState == 0 and abs(body.boundingBox.maxPoint.x - x_face) < 1e-7 and len(tiny(body)) == 0 and abs(dv + ring_expect) <= ring_expect*0.05
    print('ring trim: dV %.7f mm3 expected %.7f, bbox max x %.5f (face %.5f), tiny %d, health %s -> %s' % (dv*1000, -ring_expect*1000, body.boundingBox.maxPoint.x*10, x_face*10, len(tiny(body)), ext.healthState, 'OK' if ok else 'MISMATCH'))
    if not ok:
        ext.deleteMe(); sk.deleteMe(); print('reverted')
    print('timeline', design.timeline.count)
