"""Rebuild the 'back-tab' component's tab on the FRONT of the left carriage: a
48 x 47 mm, 0.65 mm fabric strip at x = 8.70-9.35 mm, in the gap between the
carriage-clamp-left's toothed front jaw and the carriage's front face (touching
both, no overlap).

Deletes every extrude and sketch in 'back-tab' and redraws the tab (sketch and
body 'back tab', appearance 'Curtain fabric (linen)'), then checks interference
with the left clamp and carriage. Needs the 'back-tab' component created by
2026-12-01_grommet_curtain_1.py. Supersedes the earlier narrower rebuild on the
back side of the carriage (2026-12-01). Asserts the active document is
'Ropener 1.4.0'.

Run on 2026-12-02 17:24 UTC against "Ropener 1.4.0".
One-time build recovered from the session transcript; re-running it on a model
that already has this change may duplicate or fail.
"""
import adsk.core, adsk.fusion

def run(_context: str):
    app = adsk.core.Application.get()
    assert app.activeDocument.name == 'Ropener 1.4.0'
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    occ = [o for o in root.occurrences if o.component.name == 'back-tab'][0]
    c2 = occ.component
    for i in range(c2.features.extrudeFeatures.count - 1, -1, -1):
        c2.features.extrudeFeatures.item(i).deleteMe()
    for i in range(c2.sketches.count - 1, -1, -1):
        c2.sketches.item(i).deleteMe()
    bs = c2.sketches.addWithoutEdges(c2.yZConstructionPlane); bs.name = 'back tab'
    B = lambda y, z: bs.modelToSketchSpace(adsk.core.Point3D.create(0, y/10, z/10))
    bs.sketchCurves.sketchLines.addTwoPointRectangle(B(58.0, 7.0), B(106.0, 54.0))
    bi = c2.features.extrudeFeatures.createInput(bs.profiles.item(0), adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    bi.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(0.870))
    bi.setDistanceExtent(False, adsk.core.ValueInput.createByString('0.65 mm'))
    bt = c2.features.extrudeFeatures.add(bi).bodies.item(0); bt.name = 'back tab'
    bt.appearance = design.appearances.itemByName('Curtain fabric (linen)')
    bs.isVisible = False
    C = 'Ropener Curtain V2 v17:1+'
    coll = adsk.core.ObjectCollection.create()
    for b in occ.bRepBodies: coll.add(b)
    for o in root.allOccurrences:
        if o.fullPathName in (C + 'carriage-clamp-left:1', C + 'carriage-bottom-left :1', C + 'carriage-top-left:1'):
            for b in o.bRepBodies: coll.add(b)
    ii = design.createInterferenceInput(coll); ii.areCoincidentFacesIncluded = False
    res = design.analyzeInterference(ii)
    hits = [((x.entityOne.assemblyContext.name if x.entityOne.assemblyContext else '?'), (x.entityTwo.assemblyContext.name if x.entityTwo.assemblyContext else '?'), round(x.interferenceBody.volume*1000, 3)) for x in res]
    b = bt.boundingBox
    print('tab now x %.2f..%.2f y %.0f..%.0f z %.0f..%.0f' % (b.minPoint.x*10, b.maxPoint.x*10, b.minPoint.y*10, b.maxPoint.y*10, b.minPoint.z*10, b.maxPoint.z*10))
    print('overlaps involving the tab:', [h for h in hits if 'back-tab' in h[0] or 'back-tab' in h[1]])
