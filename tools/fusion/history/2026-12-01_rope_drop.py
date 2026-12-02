"""Create root component 'rope-drop': the rope from the rope elbow down to the motor,
around the drive gear between the two bearings, and back up.

A single fitted spline ('rope path') swept by a 1.6 mm circular pipe, body 'rope',
coloured like the curtain-scene rope (Component1410). Prints an interference check
against the device and elbow parts. Aborts if 'rope-drop' already exists.

Run on 2026-12-01 00:06 UTC against "Ropener 1.4.0".
One-time build recovered from the session transcript; re-running it on a model
that already has this change may duplicate or fail.
"""
import adsk.core, adsk.fusion, math

ZR = 476.23
GC = (47.14, -959.05)
RAD = 4.10

def seg(a, b, n):
    return [tuple(a[i] + (b[i]-a[i])*k/n for i in range(3)) for k in range(1, n)]

def run(_context: str):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    if any(o.component.name == 'rope-drop' for o in root.occurrences):
        print('rope-drop exists; abort'); return
    A0, A1 = (14.0, 46.0, 505.9), (14.0, 30.0, 505.9)
    B0, B1 = (22.7, 46.0, 505.9), (22.7, 30.0, 505.9)
    QA, QB = (41.96, -930.0, ZR), (50.29, -930.0, ZR)
    RA, RB = (GC[0]-RAD, GC[1], ZR), (GC[0]+RAD, GC[1], ZR)
    pts = [A0, A1] + seg(A1, QA, 6) + [QA] + seg(QA, RA, 3) + [RA]
    for deg in range(195, 346, 15):
        a = math.radians(deg)
        pts.append((GC[0] + RAD*math.cos(a), GC[1] + RAD*math.sin(a), ZR))
    pts += [RB] + seg(RB, QB, 3) + [QB] + seg(QB, B1, 6) + [B1, B0]
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = 'rope-drop'
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.name = 'rope path'
    coll = adsk.core.ObjectCollection.create()
    for p in pts:
        coll.add(sk.modelToSketchSpace(adsk.core.Point3D.create(p[0]/10, p[1]/10, p[2]/10)))
    spl = sk.sketchCurves.sketchFittedSplines.add(coll)
    pi = comp.features.pipeFeatures.createInput(comp.features.createPath(spl, False), adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    pi.sectionType = adsk.fusion.PipeSectionTypes.CircularPipeSectionType
    pi.sectionSize = adsk.core.ValueInput.createByString('1.6 mm')
    pf = comp.features.pipeFeatures.add(pi)
    body = pf.bodies.item(0)
    body.name = 'rope'
    src = [o for o in root.allOccurrences if o.name == 'Component1410:1'][0].component.bRepBodies.item(0)
    if src.appearance: body.appearance = src.appearance
    sk.isVisible = False
    bb = body.boundingBox
    print('rope-drop: health %s, length %.0f mm, bbox x %.1f..%.1f y %.1f..%.1f z %.1f..%.1f, appearance %s' % (pf.healthState, spl.length*10, bb.minPoint.x*10, bb.maxPoint.x*10, bb.minPoint.y*10, bb.maxPoint.y*10, bb.minPoint.z*10, bb.maxPoint.z*10, body.appearance.name if body.appearance else None))
    # interference against device + elbow parts
    coll = adsk.core.ObjectCollection.create()
    for b in occ.bRepBodies: coll.add(b)
    names = ('arm-left:1', 'arm-right:1', 'arm-connector:1', 'MK8:1', 'main-body:1', 'outer-body:1', '4668K104_Permanently Lubricated 440C Stainless Steel Ball Bearing:1', '4668K104_Permanently Lubricated 440C Stainless Steel Ball Bearing:2', '92095A119:1', '92095A119:2')
    for o in root.occurrences:
        if o.name in names:
            for b in o.bRepBodies: coll.add(b)
    for o in root.allOccurrences:
        if o.fullPathName.endswith(('rope-elbow-bottom:1', 'rope-elbow-top (1):1', 'Component1407:1', 'Component1407:2')):
            for b in o.bRepBodies: coll.add(b)
    ii = design.createInterferenceInput(coll); ii.areCoincidentFacesIncluded = False
    res = design.analyzeInterference(ii)
    for x in res:
        a = x.entityOne.assemblyContext.name if x.entityOne.assemblyContext else '?'
        b2 = x.entityTwo.assemblyContext.name if x.entityTwo.assemblyContext else '?'
        if 'rope-drop' in a or 'rope-drop' in b2:
            print('  rope overlaps %s / %s: %.3f mm3' % (a, b2, x.interferenceBody.volume*1000))
