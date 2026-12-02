"""Move the XHP-4 plug (root occurrence 'XHP-4:1') into the PCB's 4-pin XH header.

Translates the occurrence by DELTA = (4.382, -1.350, 0.423) mm and captures the
position in the timeline (design.snapshots.add()), then prints the plug's contact
hole centres for checking against the header pins. The motor-wires script that
followed nudged the plug another -0.0101 mm in x to remove a tiny overlap with
the header floor.

Run on 2026-11-30 23:34 UTC against "Ropener 1.4.0".
One-time build recovered from the session transcript; re-running it on a model
that already has this change may duplicate or fail.
"""
import adsk.core, adsk.fusion

DELTA = (0.4382, -0.1350, 0.0423)  # cm

def fb(b):
    return 'x %.3f..%.3f y %.3f..%.3f z %.3f..%.3f' % (b.minPoint.x*10, b.maxPoint.x*10, b.minPoint.y*10, b.maxPoint.y*10, b.minPoint.z*10, b.maxPoint.z*10)

def run(_context: str):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    occ = {o.name: o for o in root.occurrences}
    x = occ['XHP-4:1']
    pending_before = design.snapshots.hasPendingSnapshot
    print('before', fb(x.boundingBox), '| pending position changes before:', pending_before)
    t = x.transform2
    tr = t.translation
    tr.add(adsk.core.Vector3D.create(*DELTA))
    t.translation = tr
    x.transform2 = t
    print('after ', fb(x.boundingBox))
    if design.snapshots.hasPendingSnapshot and not pending_before:
        design.snapshots.add()
        print('position captured in timeline')
    # verify: plug contact holes vs header pins
    xb = x.bRepBodies.item(0)
    for f in xb.faces:
        g = f.geometry
        if isinstance(g, adsk.core.Plane) and f.loops.count == 5:
            print('plug hole centers y:', sorted(round((lp.boundingBox.minPoint.y+lp.boundingBox.maxPoint.y)*5, 3) for lp in f.loops if not lp.isOuter), 'z', round((f.loops.item(1).boundingBox.minPoint.z+f.loops.item(1).boundingBox.maxPoint.z)*5, 3), 'bottom face x', round(f.pointOnFace.x*10, 3))
    # main-body inner floor (faces with normal +y, lowest)
    mb = occ['main-body:1'].bRepBodies.item(0)
    floors = []
    for f in mb.faces:
        g = f.geometry
        if isinstance(g, adsk.core.Plane) and abs(abs(g.normal.y)-1) < 1e-6:
            n = f.evaluator.getNormalAtPoint(f.pointOnFace)[1]
            if n.y > 0:
                floors.append((round(f.pointOnFace.y*10, 2), round(f.area*100, 1), fb(f.boundingBox)))
    for r in sorted(floors)[:6]: print('main-body up-facing face y', r)
