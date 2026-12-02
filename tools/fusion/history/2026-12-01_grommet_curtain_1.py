"""Create root component 'grommet-curtain': a pleated 0.8 mm linen curtain panel
(thin extrude of a fitted spline), four steel grommets on rod (1) and a curved
strip of glide tape on top of the rod.

Also creates the first version of the root component 'back-tab' (a 0.7 mm fabric
strip behind the left carriage). That tab was later rebuilt in place by
2026-12-02_back_tab.py (front side of the carriage, under the clamp's toothed
jaw). Adds the appearances 'Curtain fabric (linen)' and 'Glide tape' if missing.
Aborts if 'grommet-curtain' or 'back-tab' already exists.

Run on 2026-12-01 03:12 UTC against "Ropener 1.4.0".
One-time build recovered from the session transcript; re-running it on a model
that already has this change may duplicate or fail.
"""
import adsk.core, adsk.fusion, math

RX, RY = -24.0, 79.0          # rod (1) center (mm)
GY = 72.4                      # grommet center y (hole top 92.4, sits on the glide tape)
GZ = [66.0, -8.0, -110.0, -218.0]
PATH = [(-54,74), (-54,68), (-50,66), (-24,66), (2,66), (6,66), (18,63), (30,58), (33,50), (34,30), (33,10), (30,2), (18,-5), (6,-8), (2,-8), (-24,-8), (-50,-8), (-54,-10),
        (-70,-20), (-84,-36), (-90,-59), (-84,-82), (-70,-98), (-54,-108), (-50,-110), (-24,-110), (2,-110), (6,-112), (11,-136), (14,-164), (11,-192), (6,-216), (2,-218), (-24,-218), (-50,-218), (-54,-220), (-72,-236), (-86,-256)]
TOP, BOTTOM = 104.0, -250.0

def ap_named(design, app, name, base=None, rgb=None):
    ap = design.appearances.itemByName(name)
    if ap: return ap
    lib = [l for l in app.materialLibraries if l.name == 'Fusion Appearance Library'][0]
    ap = design.appearances.addByCopy(lib.appearances.itemByName(base or name), name)
    if rgb:
        for p in ap.appearanceProperties:
            if isinstance(p, adsk.core.ColorProperty) and p.id in ('opaque_albedo', 'generic_diffuse', 'surface_albedo'):
                p.value = adsk.core.Color.create(*rgb, 255); break
    return ap

def plane_y(comp, y):
    ci = comp.constructionPlanes.createInput()
    ci.setByOffset(comp.xZConstructionPlane, adsk.core.ValueInput.createByReal(y/10))
    return comp.constructionPlanes.add(ci)

def run(_context: str):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    for nm in ('grommet-curtain', 'back-tab'):
        if any(o.component.name == nm for o in root.occurrences):
            print(nm, 'exists; abort'); return
    fabric = ap_named(design, app, 'Curtain fabric (linen)', 'Plastic - Matte (White)', (214, 200, 176))
    steel = ap_named(design, app, 'Steel - Satin')
    tape = ap_named(design, app, 'Glide tape', 'Plastic - Matte (White)', (235, 240, 245))
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()); comp = occ.component; comp.name = 'grommet-curtain'
    # fabric: thin extrude of the pleat path from y=TOP down
    pl = plane_y(comp, TOP); pl.isLightBulbOn = False
    sk = comp.sketches.add(pl); sk.name = 'pleat path'
    pts = adsk.core.ObjectCollection.create()
    for (x, z) in PATH:
        pts.add(sk.modelToSketchSpace(adsk.core.Point3D.create(x/10, TOP/10, z/10)))
    spl = sk.sketchCurves.sketchFittedSplines.add(pts)
    prof = comp.createOpenProfile(spl, False)
    ei = comp.features.extrudeFeatures.createInput(prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    ei.setThinExtrude(adsk.fusion.ThinExtrudeWallLocation.Center, adsk.core.ValueInput.createByString('0.8 mm'))
    ei.setDistanceExtent(False, adsk.core.ValueInput.createByReal((TOP - BOTTOM)/10))
    ef = comp.features.extrudeFeatures.add(ei)
    fb = ef.bodies.item(0)
    bb = fb.boundingBox
    if bb.minPoint.y*10 > TOP - 1:   # went up: flip
        ef.deleteMe()
        ei = comp.features.extrudeFeatures.createInput(prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        ei.setThinExtrude(adsk.fusion.ThinExtrudeWallLocation.Center, adsk.core.ValueInput.createByString('0.8 mm'))
        ei.setDistanceExtent(False, adsk.core.ValueInput.createByReal(-(TOP - BOTTOM)/10))
        ef = comp.features.extrudeFeatures.add(ei); fb = ef.bodies.item(0)
    fb.name = 'curtain panel'; fb.appearance = fabric
    sk.isVisible = False
    print('panel y %.0f..%.0f, health %s' % (fb.boundingBox.minPoint.y*10, fb.boundingBox.maxPoint.y*10, ef.healthState))
    # grommet holes + grommets (axis along z)
    gs = comp.sketches.addWithoutEdges(comp.xYConstructionPlane); gs.name = 'grommet'
    G = lambda x, y: gs.modelToSketchSpace(adsk.core.Point3D.create(x/10, y/10, 0))
    gs.sketchCurves.sketchCircles.addByCenterRadius(G(RX, GY), 2.0)
    gs.sketchCurves.sketchCircles.addByCenterRadius(G(RX, GY), 3.0)
    disk = min(gs.profiles, key=lambda p: p.areaProperties().area)
    ring = max(gs.profiles, key=lambda p: p.areaProperties().area)
    gs.isVisible = False
    for z in GZ:
        ci = comp.features.extrudeFeatures.createInput(disk, adsk.fusion.FeatureOperations.CutFeatureOperation)
        ci.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal((z - 4)/10))
        ci.setDistanceExtent(False, adsk.core.ValueInput.createByReal(0.8))
        ci.participantBodies = [fb]
        comp.features.extrudeFeatures.add(ci)
        gi = comp.features.extrudeFeatures.createInput(ring, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        gi.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal((z - 2)/10))
        gi.setDistanceExtent(False, adsk.core.ValueInput.createByReal(0.4))
        g = comp.features.extrudeFeatures.add(gi).bodies.item(0)
        g.name = 'grommet z%.0f' % z; g.appearance = steel
    # glide tape: curved band on top of rod (1)
    ts = comp.sketches.addWithoutEdges(comp.xYConstructionPlane); ts.name = 'glide tape'
    T = lambda x, y: ts.modelToSketchSpace(adsk.core.Point3D.create(x/10, y/10, 0))
    c = T(RX, RY)
    a0, a1 = math.radians(64), math.radians(116)
    r0, r1 = 12.72, 13.32
    arcs = ts.sketchCurves.sketchArcs
    p00, p01 = T(RX + r0*math.cos(a0), RY + r0*math.sin(a0)), T(RX + r1*math.cos(a0), RY + r1*math.sin(a0))
    p10, p11 = T(RX + r0*math.cos(a1), RY + r0*math.sin(a1)), T(RX + r1*math.cos(a1), RY + r1*math.sin(a1))
    arcs.addByThreePoints(p00, T(RX, RY + r0), p10)
    arcs.addByThreePoints(p01, T(RX, RY + r1), p11)
    ts.sketchCurves.sketchLines.addByTwoPoints(p00, p01)
    ts.sketchCurves.sketchLines.addByTwoPoints(p10, p11)
    ti = comp.features.extrudeFeatures.createInput(ts.profiles.item(0), adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    ti.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(-9.5))
    ti.setDistanceExtent(False, adsk.core.ValueInput.createByReal(17.5))
    tb = comp.features.extrudeFeatures.add(ti).bodies.item(0); tb.name = 'glide tape'; tb.appearance = tape
    ts.isVisible = False
    print('grommet-curtain bodies:', [b.name for b in comp.bRepBodies])
    # ---- back tab between carriage-left back face and its clamp
    occ2 = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()); c2 = occ2.component; c2.name = 'back-tab'
    bs = c2.sketches.addWithoutEdges(c2.yZConstructionPlane); bs.name = 'back tab'
    B = lambda y, z: bs.modelToSketchSpace(adsk.core.Point3D.create(0, y/10, z/10))
    bs.sketchCurves.sketchLines.addTwoPointRectangle(B(52.0, -4.0), B(108.0, 64.0))
    bi = c2.features.extrudeFeatures.createInput(bs.profiles.item(0), adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    bi.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(2.735))
    bi.setDistanceExtent(False, adsk.core.ValueInput.createByString('0.7 mm'))
    bt = c2.features.extrudeFeatures.add(bi).bodies.item(0); bt.name = 'back tab'; bt.appearance = fabric
    bs.isVisible = False
    print('back tab bbox x %.2f..%.2f y %.0f..%.0f z %.0f..%.0f' % (bt.boundingBox.minPoint.x*10, bt.boundingBox.maxPoint.x*10, bt.boundingBox.minPoint.y*10, bt.boundingBox.maxPoint.y*10, bt.boundingBox.minPoint.z*10, bt.boundingBox.maxPoint.z*10))
    # interference: panel vs carriage-left (should be clear), grommets vs rod
    coll = adsk.core.ObjectCollection.create()
    for b in occ.bRepBodies: coll.add(b)
    for o in root.allOccurrences:
        if o.fullPathName.endswith(('carriage-bottom-left :1', 'carriage-top-left:1', 'rod (1):1', 'rod:1')):
            for b in o.bRepBodies: coll.add(b)
    ii = design.createInterferenceInput(coll); ii.areCoincidentFacesIncluded = False
    res = design.analyzeInterference(ii)
    print('grommet curtain overlaps:', [((x.entityOne.assemblyContext.name if x.entityOne.assemblyContext else '?') + '/' + x.entityOne.name, (x.entityTwo.assemblyContext.name if x.entityTwo.assemblyContext else '?') + '/' + x.entityTwo.name, round(x.interferenceBody.volume*1000, 2)) for x in res])
