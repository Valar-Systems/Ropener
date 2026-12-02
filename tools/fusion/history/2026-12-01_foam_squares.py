"""Create root component 'foam-squares': five 1 in x 2.4 mm foam mounting squares
on the back of the wall plate in a dice-five layout (one per corner, 2 mm in from
the edges, one in the centre), 'Plastic - Matte (White)'.

NOTE: the same script also creates the first 'ring-zip-ties' component (a round
1.1 mm pipe strap through the carriage slots and around each ring, plus a head).
Those ties have since been replaced by tools/fusion/zip_ties.py, so if you re-run
this file, delete the ring-zip-ties section (it aborts if either component
already exists).

Run on 2026-12-01 03:10 UTC against "Ropener 1.4.0".
One-time build recovered from the session transcript; re-running it on a model
that already has this change may duplicate or fail.
"""
import adsk.core, adsk.fusion, math

def rounded(poly, r=1.2):
    out = []
    n = len(poly)
    for i in range(n):
        p0, p1, p2 = poly[i-1], poly[i], poly[(i+1) % n]
        def towards(a, b, d):
            L = math.hypot(b[0]-a[0], b[1]-a[1]); d = min(d, L/2.5)
            return (a[0] + (b[0]-a[0])*d/L, a[1] + (b[1]-a[1])*d/L)
        out += [towards(p1, p0, r), towards(p1, p2, r)]
    return out

def app_by(design, app, name):
    ap = design.appearances.itemByName(name)
    if ap: return ap
    lib = [l for l in app.materialLibraries if l.name == 'Fusion Appearance Library'][0]
    return design.appearances.addByCopy(lib.appearances.itemByName(name), name)

def run(_context: str):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    for nm in ('foam-squares', 'ring-zip-ties'):
        if any(o.component.name == nm for o in root.occurrences):
            print(nm, 'exists; abort'); return
    # ---- foam squares: dice-five on the wall plate back (x = 93.7)
    wp = [o for o in root.occurrences if o.name == 'wall-plate:1'][0].bRepBodies.item(0).boundingBox
    xb = wp.maxPoint.x
    y0, y1, z0, z1 = wp.minPoint.y*10, wp.maxPoint.y*10, wp.minPoint.z*10, wp.maxPoint.z*10
    S, M = 25.4, 2.0
    yc, zc = (y0+y1)/2, (z0+z1)/2
    centers = [(y0+M+S/2, z0+M+S/2), (y0+M+S/2, z1-M-S/2), (y1-M-S/2, z0+M+S/2), (y1-M-S/2, z1-M-S/2), (yc, zc)]
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()); comp = occ.component; comp.name = 'foam-squares'
    sk = comp.sketches.addWithoutEdges(comp.yZConstructionPlane); sk.name = 'foam squares'
    P = lambda y, z: sk.modelToSketchSpace(adsk.core.Point3D.create(0, y/10, z/10))
    for (y, z) in centers:
        sk.sketchCurves.sketchLines.addTwoPointRectangle(P(y-S/2, z-S/2), P(y+S/2, z+S/2))
    profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles: profs.add(p)
    ei = comp.features.extrudeFeatures.createInput(profs, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    ei.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(xb))
    ei.setDistanceExtent(False, adsk.core.ValueInput.createByString('2.4 mm'))
    ef = comp.features.extrudeFeatures.add(ei)
    white = app_by(design, app, 'Plastic - Matte (White)')
    for i, b in enumerate(comp.bRepBodies):
        b.name = 'foam square %d' % (i+1); b.appearance = white
    sk.isVisible = False
    print('foam squares:', comp.bRepBodies.count, 'bodies, health', ef.healthState, '| centers (y,z):', [(round(a, 1), round(b, 1)) for a, b in centers])
    # ---- ring zip ties: loop in plane y = 74.9 through both carriage slots and around the ring
    Y = 74.9
    loops = {
      'left':  {'A': 40.65, 'B': 48.15, 'ring_x': -16.8 + math.sqrt(24**2 - (Y-72.5)**2), 'ring_z': 44.0},
      'right': {'A': 83.85, 'B': 91.35, 'ring_x': -16.8 + math.sqrt(24**2 - (Y-71.5)**2), 'ring_z': 87.0},
    }
    occ2 = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()); comp2 = occ2.component; comp2.name = 'ring-zip-ties'
    black = app_by(design, app, 'Plastic - Glossy (Black)')
    for side, d in loops.items():
        A, B, rx, rz = d['A'], d['B'], d['ring_x'], d['ring_z']
        poly = [(28.6, A), (9.0, A), (rx - 0.6, rz - 2.75), (rx - 2.7, rz), (rx - 0.6, rz + 2.75), (9.0, B), (28.6, B)]
        sk2 = comp2.sketches.add(comp2.xYConstructionPlane); sk2.name = 'ring zip tie ' + side
        pts = adsk.core.ObjectCollection.create()
        for (x, z) in rounded(poly):
            pts.add(sk2.modelToSketchSpace(adsk.core.Point3D.create(x/10, Y/10, z/10)))
        spl = sk2.sketchCurves.sketchFittedSplines.add(pts); spl.isClosed = True
        sk2.isVisible = False
        pf = None
        for stype in (adsk.fusion.PipeSectionTypes.SquarePipeSectionType, adsk.fusion.PipeSectionTypes.CircularPipeSectionType):
            try:
                pi = comp2.features.pipeFeatures.createInput(comp2.features.createPath(spl, False), adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
                pi.sectionType = stype; pi.sectionSize = adsk.core.ValueInput.createByString('1.1 mm')
                pf = comp2.features.pipeFeatures.add(pi); break
            except Exception as e:
                print(side, 'pipe failed', str(e)[:50])
        if not pf: continue
        b = pf.bodies.item(0); b.name = 'ring strap ' + side; b.appearance = black
        hs = comp2.sketches.addWithoutEdges(comp2.xYConstructionPlane); hs.name = 'ring zip head ' + side
        H = lambda x, y: hs.modelToSketchSpace(adsk.core.Point3D.create(x/10, y/10, 0))
        hs.sketchCurves.sketchLines.addTwoPointRectangle(H(29.2, Y - 2.2), H(32.2, Y + 2.2))
        hi = comp2.features.extrudeFeatures.createInput(hs.profiles.item(0), adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        hi.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal((A + B)/2/10 - 0.22))
        hi.setDistanceExtent(False, adsk.core.ValueInput.createByString('4.4 mm'))
        he = comp2.features.extrudeFeatures.add(hi)
        he.bodies.item(0).name = 'ring zip head ' + side; he.bodies.item(0).appearance = black
        hs.isVisible = False
        print('ring zip tie %s: ring x %.2f, strap length %.0f mm, health %s/%s' % (side, rx, spl.length*10, pf.healthState, he.healthState))
    coll = adsk.core.ObjectCollection.create()
    for b in occ2.bRepBodies: coll.add(b)
    for o in root.allOccurrences:
        if o.fullPathName.endswith(('carriage-bottom-left :1', 'carriage-bottom-right:1', 'carriage-top-left:1', 'carriage-top-right:1', 'ring:1', 'ring:2', 'tube1:1', 'tube1:2')) or o.name.startswith('99461A942_Phillips Rounded Head Thread-Forming Screws (2)'):
            for b in o.bRepBodies: coll.add(b)
    ii = design.createInterferenceInput(coll); ii.areCoincidentFacesIncluded = False
    res = design.analyzeInterference(ii)
    hits = [(x.entityOne.assemblyContext.name if x.entityOne.assemblyContext else '?', x.entityTwo.assemblyContext.name if x.entityTwo.assemblyContext else '?', round(x.interferenceBody.volume*1000, 3)) for x in res]
    print('ring zip-tie overlaps:', [h for h in hits if 'ring-zip-ties' in h[0] or 'ring-zip-ties' in h[1]])
