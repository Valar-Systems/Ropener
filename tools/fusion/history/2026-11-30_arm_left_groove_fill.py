"""arm-left: fill the 0.0003 mm groove (sliver) in the arm-connector slot wall.

Adds a 0.05 mm Join extrude named "Groove fill 0.0003" (sketch "Groove fill") on
the slot wall at x = 9.536 mm (component space), so that wall becomes one face
again (306.030 mm2, same as arm-right). Checks the volume change, face count and
body health, and deletes the feature again if the result isn't clean.
Earlier attempts in the session (abort / reverted) are superseded by this one.

Run on 2026-11-30 20:30 UTC against "Ropener 1.4.0".
One-time build recovered from the session transcript; re-running it on a model
that already has this change may duplicate or fail.
"""
import adsk.core, adsk.fusion

WALL_X = 0.9536050  # cm

def tiny(body):
    return [f for f in body.faces if f.area*100 < 0.5]

def run(_context: str):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    occ = [o for o in root.occurrences if o.component.name == 'arm-left'][0]
    comp = occ.component
    body = comp.bRepBodies.item(0)
    v0, n0, t0 = body.volume*1000, body.faces.count, len(tiny(body))
    sl = [f for f in tiny(body) if isinstance(f.geometry, adsk.core.Cylinder)][0]
    z_lo, z_hi = sl.boundingBox.minPoint.z, sl.boundingBox.maxPoint.z
    zend = [f.pointOnFace.z for f in body.faces if isinstance(f.geometry, adsk.core.Plane) and abs(abs(f.geometry.normal.z)-1) < 1e-6 and abs(f.pointOnFace.z - z_hi) < 1e-5][0]
    wall = [f for f in body.faces if isinstance(f.geometry, adsk.core.Plane) and abs(abs(f.geometry.normal.x)-1) < 1e-6 and abs(f.pointOnFace.x - WALL_X) < 1e-6 and f.boundingBox.maxPoint.y*10 > 12][0]
    n = wall.evaluator.getNormalAtPoint(wall.pointOnFace)[1]
    sk = comp.sketches.addWithoutEdges(wall)
    sk.name = 'Groove fill'
    P = lambda y, z: sk.modelToSketchSpace(adsk.core.Point3D.create(WALL_X, y/10, z))
    sk.sketchCurves.sketchLines.addTwoPointRectangle(P(-2.96, z_lo - 0.015), P(-2.87, zend))
    if sk.profiles.count != 1:
        print('ABORT profiles', sk.profiles.count); sk.deleteMe(); return
    ei = comp.features.extrudeFeatures.createInput(sk.profiles.item(0), adsk.fusion.FeatureOperations.JoinFeatureOperation)
    ei.setDistanceExtent(False, adsk.core.ValueInput.createByReal(-0.005 if n.x > 0 else 0.005))
    ei.participantBodies = [body]
    ext = comp.features.extrudeFeatures.add(ei)
    body = comp.bRepBodies.item(0)
    v1, n1, t1 = body.volume*1000, body.faces.count, len(tiny(body))
    print('volume %.6f -> %.6f (delta %.7f mm3)  faces %d -> %d  tiny %d -> %d  health %s  bodies %d' % (v0, v1, v1-v0, n0, n1, t0, t1, ext.healthState, comp.bRepBodies.count))
    if t1 != 0 or not (0 < v1-v0 < 0.0002) or comp.bRepBodies.count != 1 or ext.healthState != 0:
        ext.deleteMe(); sk.deleteMe()
        print('NOT CLEAN -> reverted, timeline', design.timeline.count)
        return
    ext.name = 'Groove fill 0.0003'
    sk.isVisible = False
    app.userInterface.activeSelections.clear()
    # confirm the wall is one face again
    walls = [f for f in body.faces if isinstance(f.geometry, adsk.core.Plane) and abs(abs(f.geometry.normal.x)-1) < 1e-6 and abs(f.pointOnFace.x - WALL_X) < 1e-6]
    print('slot wall faces at x=9.536: %d, areas %s' % (len(walls), ['%.3f' % (w.area*100) for w in walls]))
    print('OK, timeline', design.timeline.count, 'feature', ext.name)
