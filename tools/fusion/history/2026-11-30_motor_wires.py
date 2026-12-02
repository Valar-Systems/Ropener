"""Create root component 'motor-wires': four 1 mm wires (black, green, red, blue)
from the bottom of the NEMA 17 motor, along the housing floor, up between the
motor and the PCB and into the top of the XHP-4 plug.

Each wire is a fitted-spline sketch path ('wire paths') swept by a 1.0 mm circular
pipe, with its own 'Wire <colour>' appearance. Before that, step 1 moves 'XHP-4:1'
by -0.0101 mm in x so the plug sits exactly on the header floor (captured in the
timeline). Aborts if 'motor-wires' already exists.

Run on 2026-11-30 23:34 UTC against "Ropener 1.4.0".
One-time build recovered from the session transcript; re-running it on a model
that already has this change may duplicate or fail.
"""
import adsk.core, adsk.fusion

COLORS = [('Black', 'Plastic - Glossy (Black)'), ('Green', 'Plastic - Glossy (Green)'), ('Red', 'Plastic - Glossy (Red)'), ('Blue', 'Plastic - Glossy (Blue)')]
PIN_Y = [-971.73, -969.23, -966.73, -964.23]
ZP = 439.083

def path_pts(k):
    dz = (k - 1.5) * 1.05
    y = PIN_Y[k]
    return [(74.9, y, ZP), (72.6, y, ZP), (70.9, y - 1.8, ZP + 0.6*dz), (70.3, -977.0, ZP + dz), (69.0, -985.5, 437.0 + dz),
            (60.0, -988.0, 428.0 + dz), (50.5, -987.5, 416.0 + dz), (47.6, -983.5, 412.0 + dz), (47.2, -980.6, 411.6 + dz), (47.2, -979.4, 411.6 + dz)]

def find(o, name):
    for c in o.childOccurrences:
        if c.name.startswith(name): return c
        r = find(c, name)
        if r: return r

def run(_context: str):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    occ = {o.name: o for o in root.occurrences}
    if any(o.component.name == 'motor-wires' for o in root.occurrences):
        print('motor-wires already exists; abort'); return
    # 1) remove the 0.01 mm plug/header-floor overlap
    x = occ['XHP-4:1']
    plug_deep = x.boundingBox.maxPoint.x
    hb = max(find(occ['VAL3000:1'], 'BxB-XH-A_04').bRepBodies, key=lambda b: b.volume)
    floor = [f for f in hb.faces if isinstance(f.geometry, adsk.core.Plane) and f.loops.count == 5 and f.evaluator.getNormalAtPoint(f.pointOnFace)[1].x < 0][0].pointOnFace.x
    dx = floor - plug_deep
    pend = design.snapshots.hasPendingSnapshot
    if abs(dx) > 1e-6:
        t = x.transform2; tr = t.translation; tr.x += dx; t.translation = tr; x.transform2 = t
        if design.snapshots.hasPendingSnapshot and not pend: design.snapshots.add()
    print('plug deepest face now x %.4f, header floor x %.4f (adjusted %.4f mm)' % (x.boundingBox.maxPoint.x*10, floor*10, dx*10))
    # 2) wires
    wocc = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = wocc.component
    comp.name = 'motor-wires'
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.name = 'wire paths'
    lib = [l for l in app.materialLibraries if l.name == 'Fusion Appearance Library'][0]
    made = []
    for k, (cname, libname) in enumerate(COLORS):
        pts = adsk.core.ObjectCollection.create()
        for (px, py, pz) in path_pts(k):
            pts.add(sk.modelToSketchSpace(adsk.core.Point3D.create(px/10, py/10, pz/10)))
        spl = sk.sketchCurves.sketchFittedSplines.add(pts)
        path = comp.features.createPath(spl, False)
        pi = comp.features.pipeFeatures.createInput(path, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        pi.sectionType = adsk.fusion.PipeSectionTypes.CircularPipeSectionType
        pi.sectionSize = adsk.core.ValueInput.createByString('1.0 mm')
        pf = comp.features.pipeFeatures.add(pi)
        body = pf.bodies.item(0)
        body.name = 'wire ' + cname.lower()
        ap = design.appearances.itemByName('Wire ' + cname) or design.appearances.addByCopy(lib.appearances.itemByName(libname), 'Wire ' + cname)
        body.appearance = ap
        bb = body.boundingBox
        made.append(body.name)
        print('%s: health %s, thickness check %.3f mm, length %.1f mm' % (body.name, pf.healthState, min(bb.maxPoint.z-bb.minPoint.z, 99)*10, spl.length*10))
    sk.isVisible = False
    print('created', made)
