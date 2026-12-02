"""How every image in media/build-guide/ was rendered (data only, nothing runs on import).

Recovered from the Claude Code session that made the images (2026-11-30 to 2026-12-02,
times UTC). For each PNG this records the LAST pipeline that wrote it:

  RENDERS['<file>.png'] = {
      'rendered':   when the post-processing step wrote the file (UTC),
      'template':   which staging code ran the STEP:
                      'tools/build-guide/stage.py'  the repo copy (current),
                      'stage2.py'                   its scratchpad predecessor (same STEP format;
                                                    it also accepted 'ortho', now dropped),
                      'stage_template.py'           the first, motor-body template (see below),
                      'inline'                      no template; see 'inline_script',
      'step':       the STEP dict exactly as used, with the session's constants
                    (C = 'Ropener Curtain V2 v17:1+', TF, BR, NUT, ...) resolved to full
                    occurrence paths. Run it with tools/build-guide/stage.py (README.md there),
      'pre':        optional code that ran before staging (e.g. switching the active document),
      'extra':      optional code that ran inside run() right after staging (hiding bodies,
                    printing viewport.modelToViewSpace() positions for label leaders...);
                    adsk.core / adsk.fusion are imported; other names it needs are in
                    'consts' or set by 'pre',
      'extra_scripts': optional separate Fusion scripts run after staging and before the
                    screenshot (camera tweaks, appearance edits),
      'screenshot': Fusion MCP read arguments (queryType 'screenshot'),
      'post':       {'tool': 'finish'}                                 finish.py <shot> <out>
                    {'tool': 'label', 'args': <spec>}                  label.py <shot> <out> '<json spec>'
                    {'tool': 'pair', 'args': {'captions': [a, b], 'vertical': bool}}
                                         pair.py <a> <b> "<a>" "<b>" <out> [v]
                    {'tool': 'inline', 'code': ...}                    one-off PIL code
  }

A pair has no top-level 'step'/'screenshot'; instead 'parts' lists each half (its
intermediate 'file' name, step, screenshot and the finish.py run that made it), in the
order given to pair.py.

stage_template.py (images 06a-12) matched 'show'/'fade' against root occurrence names,
which equal fullPathName for root occurrences, so those STEPs work with stage.py. One
difference: when a STEP had no 'focus', stage_template.py used Fusion's fit-to-view
(camera.isFitView = True), while stage.py always places the camera from 'dir'/'zoom'.
Re-rendering 06a, 07, 09 or 10 with stage.py may therefore need a 'zoom' tweak.

Model changes these images depend on (motor wires, rope drop, zip ties, foam squares,
curtains, back tab) are in tools/fusion/ and tools/fusion/history/.
"""


RENDERS = {
    # Rendered before the staging template existed: 'inline_script' staged it (its STEP has
    # no 'name'), then the 'extra_scripts' entry faded the housing to 0.28 and set the
    # 'Guide ctx' gray to (188, 193, 200), the colour stage.py uses. With stage.py this is
    # roughly STEP = {'name': '05', 'show': <same>, 'fade': {'main-body:1': 0.28,
    # 'outer-body:1': 0.28}, 'dir': (-0.55, 0.5, 1.0)}, except the inline script used
    # Fusion's fit-to-view instead of a computed camera distance.
    # The inline script reads/writes the fusion state file (session temp folder originally) saved by an earlier
    # state-save script (not recorded here); tools/build-guide/stage.py does both itself.
    '05-motor-in-housing.png': {
        'rendered': '2026-11-30T23:25Z',
        'template': 'inline',
        'step': {
            'show': {
                'main-body:1': 'ctx',
                'outer-body:1': 'ctx',
                'NEMA 17 v4:6': 'new',
                '91294A130:1': 'screw',
                '91294A130:5': 'screw',
            },
            'dir': (-0.55, 0.5, 1.0),
            'target': None,
        },
        'inline_script': r'''import adsk.core, adsk.fusion, json, os, math

STATE = __import__('os').path.join(__import__('tempfile').gettempdir(), 'ropener_guide_state.json')
PALETTE = {'ctx': (205, 205, 205), 'new': (47, 127, 216), 'screw': (216, 58, 58), 'bearing': (59, 170, 92), 'nut': (242, 140, 40), 'spring': (142, 68, 173)}
STEP = {
  'show': {'main-body:1': 'ctx', 'outer-body:1': 'ctx', 'NEMA 17 v4:6': 'new', '91294A130:1': 'screw', '91294A130:5': 'screw'},
  'dir': (-0.55, 0.5, 1.0), 'target': None,
}

def guide_appearance(design, app, role):
    name = 'Guide ' + role
    ap = design.appearances.itemByName(name)
    if ap: return ap
    lib = [l for l in app.materialLibraries if l.name == 'Fusion Appearance Library'][0]
    src = lib.appearances.itemByName('Plastic - Matte (White)')
    ap = design.appearances.addByCopy(src, name)
    r, g, b = PALETTE[role]
    prop = None
    for p in ap.appearanceProperties:
        if isinstance(p, adsk.core.ColorProperty) and p.id in ('opaque_albedo', 'generic_diffuse', 'surface_albedo'):
            prop = p; break
    if prop is None:
        prop = [p for p in ap.appearanceProperties if isinstance(p, adsk.core.ColorProperty)][0]
    prop.value = adsk.core.Color.create(r, g, b, 255)
    return ap

def run(_context: str):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    st = json.load(open(STATE))
    if 'analyses' not in st:
        st['analyses'] = {a.name: a.isLightBulbOn for a in design.analyses}
        json.dump(st, open(STATE, 'w'), indent=0)
    for a in design.analyses:
        if a.isLightBulbOn: a.isLightBulbOn = False
    show = STEP['show']
    names = [o.name for o in root.occurrences]
    missing = [n for n in show if n not in names]
    if missing:
        print('MISSING', missing); return
    for o in root.occurrences:
        on = o.name in show
        if o.isLightBulbOn != on: o.isLightBulbOn = on
        if on:
            role = show[o.name]
            o.appearance = None if role == 'natural' else guide_appearance(design, app, role)
    for o in root.allOccurrences:
        if o.name.startswith('IND-SMD_L3.0-W3.0-H1.5_FNR30XXS'):
            o.isLightBulbOn = False
    vp = app.activeViewport
    vp.visualStyle = adsk.core.VisualStyles.ShadedWithVisibleEdgesOnlyVisualStyle
    bb = None
    for o in root.occurrences:
        if o.name in show:
            bb = o.boundingBox if bb is None else (bb.combine(o.boundingBox) and bb)
    c = adsk.core.Point3D.create((bb.minPoint.x+bb.maxPoint.x)/2, (bb.minPoint.y+bb.maxPoint.y)/2, (bb.minPoint.z+bb.maxPoint.z)/2)
    d = adsk.core.Vector3D.create(*STEP['dir']); d.normalize(); d.scaleBy(60)
    eye = c.copy(); eye.translateBy(d)
    cam = vp.camera
    cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType
    cam.target = c; cam.eye = eye; cam.upVector = adsk.core.Vector3D.create(0, 1, 0)
    cam.isFitView = True
    vp.camera = cam
    vp.refresh()
    print('staged', len(show), 'parts; target (%.1f, %.1f, %.1f)' % (c.x*10, c.y*10, c.z*10))
''',
        'extra_scripts': [
            r'''import adsk.core, adsk.fusion, json

STATE = __import__('os').path.join(__import__('tempfile').gettempdir(), 'ropener_guide_state.json')
FADE = {'main-body:1': 0.28, 'outer-body:1': 0.28}

def run(_context: str):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    st = json.load(open(STATE))
    st.setdefault('opacity', {})
    for o in root.occurrences:
        if o.name in FADE:
            for b in o.component.bRepBodies:
                key = o.component.name + '|' + b.name
                if key not in st['opacity']:
                    st['opacity'][key] = b.opacity
                b.opacity = FADE[o.name]
                print('faded', key, 'was', st['opacity'][key])
    json.dump(st, open(STATE, 'w'), indent=0)
    # cooler neutral gray for context parts
    ap = design.appearances.itemByName('Guide ctx')
    for p in ap.appearanceProperties:
        if isinstance(p, adsk.core.ColorProperty) and p.id in ('opaque_albedo', 'generic_diffuse', 'surface_albedo'):
            p.value = adsk.core.Color.create(188, 193, 200, 255)
    app.activeViewport.refresh()
''',
        ],
        'screenshot': {'width': 1200, 'height': 900, 'direction': 'current', 'transparentBackground': True},
        'post': {'tool': 'finish'},
    },

    # Staged before stage_template.py gained per-body highlight overrides (2026-11-30 23:43Z),
    # so only occurrence colours were set; stage.py also recolours bodies with their own appearance.
    '06a-pcb-mounted.png': {
        'rendered': '2026-11-30T23:42Z',
        'template': 'stage_template.py',
        'step': {
            'name': '06a',
            'show': {
                'wall-plate:1': 'ctx',
                'VAL3000:1': 'natural',
                '99461A942_Phillips Rounded Head Thread-Forming Screws (1):5': 'screw',
                '99461A942_Phillips Rounded Head Thread-Forming Screws (1):6': 'screw',
                '99461A942_Phillips Rounded Head Thread-Forming Screws (1):7': 'screw',
                '99461A942_Phillips Rounded Head Thread-Forming Screws (1):8': 'screw',
            },
            'dir': (-1.0, 0.55, 0.55),
        },
        'screenshot': {'width': 1200, 'height': 900, 'direction': 'current', 'transparentBackground': True},
        'post': {'tool': 'finish'},
    },

    # Staged before stage_template.py gained per-body highlight overrides (2026-11-30 23:43Z),
    # so only occurrence colours were set; stage.py also recolours bodies with their own appearance.
    '06b-motor-wires.png': {
        'rendered': '2026-11-30T23:42Z',
        'template': 'stage_template.py',
        'step': {
            'name': '06b',
            'show': {
                'main-body:1': 'ctx',
                'wall-plate:1': 'ctx',
                'NEMA 17 v4:6': 'ctx',
                'motor-wires:1': 'natural',
                'XHP-4:1': 'new',
                'VAL3000:1': 'natural',
            },
            'fade': {'main-body:1': 0.18, 'wall-plate:1': 0.18},
            'dir': (-0.1, -0.3, 1.0),
            'focus': ['motor-wires:1', 'XHP-4:1'],
            'zoom': 1.45,
        },
        'screenshot': {'width': 1200, 'height': 900, 'direction': 'current', 'transparentBackground': True},
        'post': {'tool': 'finish'},
    },

    '07-wallplate-buttons.png': {
        'rendered': '2026-11-30T23:43Z',
        'template': 'stage_template.py',
        'step': {
            'name': '07',
            'show': {
                'main-body:1': 'ctx',
                'outer-body:1': 'ctx',
                'wall-plate:1': 'new',
                'button:1': 'nut',
                'button:2': 'nut',
                '99461A942_Phillips Rounded Head Thread-Forming Screws (1):1': 'screw',
                '99461A942_Phillips Rounded Head Thread-Forming Screws (1):2': 'screw',
                '99461A942_Phillips Rounded Head Thread-Forming Screws (1):3': 'screw',
                '99461A942_Phillips Rounded Head Thread-Forming Screws (1):4': 'screw',
            },
            'dir': (0.95, 0.7, 0.55),
        },
        'screenshot': {'width': 1200, 'height': 900, 'direction': 'current', 'transparentBackground': True},
        'post': {'tool': 'finish'},
    },

    '08-drive-pulley.png': {
        'rendered': '2026-11-30T23:43Z',
        'template': 'stage_template.py',
        'step': {
            'name': '08',
            'show': {
                'main-body:1': 'ctx',
                'outer-body:1': 'ctx',
                'wall-plate:1': 'ctx',
                'button:1': 'ctx',
                'button:2': 'ctx',
                'NEMA 17 v4:6': 'ctx',
                'MK8:1': 'new',
                '7289A11_Black-Oxide Alloy Steel Hex L-Key:1': 'natural',
            },
            'dir': (-0.55, 0.3, 1.0),
            'focus': ['MK8:1', '7289A11_Black-Oxide Alloy Steel Hex L-Key:1'],
            'zoom': 1.5,
        },
        'screenshot': {'width': 1200, 'height': 900, 'direction': 'current', 'transparentBackground': True},
        'post': {'tool': 'finish'},
    },

    '09-arms.png': {
        'rendered': '2026-11-30T23:44Z',
        'parts': [
            {
                'file': '09-front.png',
                'template': 'stage_template.py',
                'step': {
                    'name': '09',
                    'show': {
                        'arm-left:1': 'ctx',
                        'arm-right:1': 'ctx',
                        '4668K104_Permanently Lubricated 440C Stainless Steel Ball Bearing:1': 'bearing',
                        '4668K104_Permanently Lubricated 440C Stainless Steel Ball Bearing:2': 'bearing',
                        '97259A101_Low-Strength Steel Thin Square Nut:1': 'nut',
                        '97259A101_Low-Strength Steel Thin Square Nut:2': 'nut',
                        '97259A101:2': 'nut',
                        '92095A119:1': 'screw',
                        '92095A119:2': 'screw',
                    },
                    'fade': {'arm-left:1': 0.35, 'arm-right:1': 0.35},
                    'dir': (-0.45, 0.35, 1.0),
                },
                'screenshot': {
                    'width': 1200,
                    'height': 900,
                    'direction': 'current',
                    'transparentBackground': True,
                },
                'post': {'tool': 'finish'},
            },
            {
                'file': '09-back.png',
                'template': 'stage_template.py',
                'step': {
                    'name': '09',
                    'show': {
                        'arm-left:1': 'ctx',
                        'arm-right:1': 'ctx',
                        '4668K104_Permanently Lubricated 440C Stainless Steel Ball Bearing:1': 'bearing',
                        '4668K104_Permanently Lubricated 440C Stainless Steel Ball Bearing:2': 'bearing',
                        '97259A101_Low-Strength Steel Thin Square Nut:1': 'nut',
                        '97259A101_Low-Strength Steel Thin Square Nut:2': 'nut',
                        '97259A101:2': 'nut',
                        '92095A119:1': 'screw',
                        '92095A119:2': 'screw',
                    },
                    'fade': {'arm-left:1': 0.35, 'arm-right:1': 0.35},
                    'dir': (-0.75, 0.4, -0.75),
                },
                'screenshot': {
                    'width': 1200,
                    'height': 900,
                    'direction': 'current',
                    'transparentBackground': True,
                },
                'post': {'tool': 'finish'},
            },
        ],
        'post': {
            'tool': 'pair',
            'args': {'captions': ['Front', 'Back'], 'vertical': False},
            'note': 'Done with inline PIL code (below) before pair.py existed; same layout as pair.py side by side.',
            'code': r'''from PIL import Image, ImageDraw, ImageFont
a, b = Image.open('09-front.png'), Image.open('09-back.png')
h = max(a.height, b.height)
pad = 30
out = Image.new('RGB', (a.width + b.width + pad, h + 50), 'white')
out.paste(a, (0, 50 + (h - a.height)//2)); out.paste(b, (a.width + pad, 50 + (h - b.height)//2))
d = ImageDraw.Draw(out)
try:
    f = ImageFont.truetype('C:/Windows/Fonts/segoeui.ttf', 30)
except Exception:
    f = ImageFont.load_default()
for x0, w, label in ((0, a.width, 'Front'), (a.width + pad, b.width, 'Back')):
    tw = d.textlength(label, font=f)
    d.text((x0 + (w - tw)/2, 8), label, fill=(90, 90, 90), font=f)
if out.width > 1400:
    out = out.resize((1400, round(out.height*1400/out.width)), Image.LANCZOS)
out.save('C:/Github/Ropener/media/build-guide/09-arms.png', optimize=True)
print(out.size)
''',
        },
    },

    '10-arms-connector.png': {
        'rendered': '2026-11-30T23:47Z',
        'template': 'stage_template.py',
        'step': {
            'name': '10',
            'show': {
                'main-body:1': 'ctx',
                'outer-body:1': 'ctx',
                'wall-plate:1': 'ctx',
                'button:1': 'ctx',
                'button:2': 'ctx',
                'NEMA 17 v4:6': 'ctx',
                'MK8:1': 'ctx',
                'arm-left:1': 'new',
                'arm-right:1': 'new',
                'arm-connector:1': 'new',
                '4668K104_Permanently Lubricated 440C Stainless Steel Ball Bearing:1': 'ctx',
                '4668K104_Permanently Lubricated 440C Stainless Steel Ball Bearing:2': 'ctx',
                '92095A119:1': 'ctx',
                '92095A119:2': 'ctx',
                '92095A201_Button Head Hex Drive Screw:1': 'screw',
                '92095A201_Button Head Hex Drive Screw:2': 'screw',
            },
            'dir': (-0.5, 0.45, 1.0),
        },
        'consts': {'BR': '4668K104_Permanently Lubricated 440C Stainless Steel Ball Bearing:%d'},
        'extra': r'''import adsk.core, adsk.fusion
design = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
for o in design.rootComponent.occurrences:
    if o.name in ('button:1', '92095A201_Button Head Hex Drive Screw:1', BR % 1):
        b = o.component.bRepBodies.item(0)
        print(o.name, '| body:', b.appearance.name if b.appearance else None, '| occ:', o.appearance.name if o.appearance else None)
''',
        'screenshot': {'width': 1200, 'height': 900, 'direction': 'current', 'transparentBackground': True},
        'post': {'tool': 'finish'},
    },

    '11-pulley-alignment.png': {
        'rendered': '2026-11-30T23:47Z',
        'template': 'stage_template.py',
        'step': {
            'name': '11',
            'show': {
                'outer-body:1': 'ctx',
                'main-body:1': 'ctx',
                'NEMA 17 v4:6': 'ctx',
                'MK8:1': 'new',
                '4668K104_Permanently Lubricated 440C Stainless Steel Ball Bearing:1': 'bearing',
                '4668K104_Permanently Lubricated 440C Stainless Steel Ball Bearing:2': 'bearing',
                'arm-left:1': 'ctx',
                'arm-right:1': 'ctx',
                'arm-connector:1': 'ctx',
                '92095A119:1': 'ctx',
                '92095A119:2': 'ctx',
            },
            'fade': {'arm-left:1': 0.22, 'arm-right:1': 0.22, 'arm-connector:1': 0.15},
            'dir': (0.0, 1.0, 0.22),
            'up': (0, 0, -1),
            'focus': [
                'MK8:1',
                '4668K104_Permanently Lubricated 440C Stainless Steel Ball Bearing:1',
                '4668K104_Permanently Lubricated 440C Stainless Steel Ball Bearing:2',
            ],
            'zoom': 1.25,
        },
        'screenshot': {'width': 1200, 'height': 900, 'direction': 'current', 'transparentBackground': True},
        'post': {'tool': 'finish'},
    },

    '12-arms-bottom.png': {
        'rendered': '2026-11-30T23:48Z',
        'template': 'stage_template.py',
        'step': {
            'name': '12',
            'show': {
                'main-body:1': 'ctx',
                'outer-body:1': 'ctx',
                'MK8:1': 'ctx',
                'arm-left:1': 'ctx',
                'arm-right:1': 'ctx',
                'arm-connector:1': 'ctx',
                '4668K104_Permanently Lubricated 440C Stainless Steel Ball Bearing:1': 'ctx',
                '4668K104_Permanently Lubricated 440C Stainless Steel Ball Bearing:2': 'ctx',
                '92095A119:1': 'ctx',
                '92095A119:2': 'ctx',
                'Spring 0.8x5x15 compressed to 11mm:1': 'spring',
                '92095A201_Button Head Hex Drive Screw:3': 'screw',
                '97259A101:2': 'nut',
            },
            'fade': {'arm-left:1': 0.3, 'arm-right:1': 0.3},
            'dir': (-0.85, -0.3, 0.75),
            'focus': ['arm-left:1', 'arm-right:1'],
            'zoom': 1.05,
        },
        'screenshot': {'width': 1200, 'height': 900, 'direction': 'current', 'transparentBackground': True},
        'post': {'tool': 'finish'},
    },

    '13-mounting-squares.png': {
        'rendered': '2026-12-01T03:13Z',
        'template': 'stage2.py',
        'step': {
            'name': '13',
            'show': {
                'main-body:1': 'ctx',
                'outer-body:1': 'ctx',
                'wall-plate:1': 'ctx',
                'button:1': 'ctx',
                'button:2': 'ctx',
                'arm-left:1': 'ctx',
                'arm-right:1': 'ctx',
                'arm-connector:1': 'ctx',
                'foam-squares:1': 'new',
            },
            'dir': (1.0, 0.4, -0.55),
            'zoom': 1.0,
        },
        'screenshot': {'width': 1100, 'height': 900, 'direction': 'current', 'transparentBackground': True},
        'post': {'tool': 'finish'},
    },

    # 'ortho': True gave a blank screenshot, so the two 'extra_scripts' switched the camera to
    # perspective and moved it in (stage.py no longer supports 'ortho'). Post-processing was
    # one-off inline PIL code, not finish/label/pair: it crops rows 150-430, finds the four
    # blue part clusters and writes four labels above them. 'src' is the screenshot.
    '15-setup-overview.png': {
        'rendered': '2026-11-30T23:58Z',
        'template': 'stage2.py',
        'step': {
            'name': '15',
            'show': {
                'Ropener Curtain V2 v17:1+rod (1):1': 'ctx',
                'Ropener Curtain V2 v17:1+rod:1': 'ctx',
                'Ropener Curtain V2 v17:1+Component1410:1': 'rope',
                'Ropener Curtain V2 v17:1+wall-hook-top:1': 'ctx',
                'Ropener Curtain V2 v17:1+wall-hook-top:2': 'ctx',
                'Ropener Curtain V2 v17:1+wall-hook-top:4': 'ctx',
                'Ropener Curtain V2 v17:1+wall-hook-bottom:1': 'ctx',
                'Ropener Curtain V2 v17:1+wall-hook-bottom:2': 'ctx',
                'Ropener Curtain V2 v17:1+wall-hook-bottom:4': 'ctx',
                'Ropener Curtain V2 v17:1+rope-right-angle:1+rope-elbow-bottom:1': 'new',
                'Ropener Curtain V2 v17:1+rope-elbow-top (1):1': 'new',
                'Ropener Curtain V2 v17:1+end-pulley:1+end-pulley-bottom:1': 'new',
                'Ropener Curtain V2 v17:1+end-pulley:1+end-pulley-top:1': 'new',
                'Ropener Curtain V2 v17:1+v623 v1:1': 'new',
                'Ropener Curtain V2 v17:1+carriage-bottom-left :1': 'new',
                'Ropener Curtain V2 v17:1+carriage-bottom-right:1': 'new',
                'Ropener Curtain V2 v17:1+carriage-top-left:1': 'new',
                'Ropener Curtain V2 v17:1+carriage-top-right:1': 'new',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):16': 'screw',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):18': 'screw',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):23': 'screw',
            },
            'dir': (-1.0, 0.3, 0.0),
            'ortho': True,
            'focus': ['Ropener Curtain V2 v17:1+rod (1):1', 'Ropener Curtain V2 v17:1+rod:1'],
            'zoom': 1.0,
        },
        'extra_scripts': [
            r'''import adsk.core, adsk.fusion, math

def run(_context: str):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    occs = {o.fullPathName: o for o in root.allOccurrences}
    C = 'Ropener Curtain V2 v17:1+'
    bb = None
    for p in (C + 'rod (1):1', C + 'rod:1'):
        b = occs[p].boundingBox
        bb = adsk.core.BoundingBox3D.create(b.minPoint, b.maxPoint) if bb is None else (bb.combine(b) and bb)
    c = adsk.core.Point3D.create((bb.minPoint.x+bb.maxPoint.x)/2, (bb.minPoint.y+bb.maxPoint.y)/2, (bb.minPoint.z+bb.maxPoint.z)/2)
    vp = app.activeViewport
    cam = vp.camera
    print('camera type before', cam.cameraType, 'eye', cam.eye.asArray(), 'target', cam.target.asArray(), 'extents', cam.viewExtents)
    cam.cameraType = adsk.core.CameraTypes.PerspectiveCameraType
    d = adsk.core.Vector3D.create(-1.0, 0.3, 0.0); d.normalize()
    half = (bb.maxPoint.z - bb.minPoint.z) / 2
    dist = half / math.tan(cam.perspectiveAngle / 2) * 1.08
    d.scaleBy(dist)
    eye = c.copy(); eye.translateBy(d)
    cam.target = c; cam.eye = eye; cam.upVector = adsk.core.Vector3D.create(0, 1, 0)
    cam.isFitView = False
    vp.camera = cam
    vp.refresh()
    cam = vp.camera
    print('after: eye', [round(v*10) for v in cam.eye.asArray()], 'target', [round(v*10) for v in cam.target.asArray()], 'fov deg', round(math.degrees(cam.perspectiveAngle), 1), 'viewport', vp.width, vp.height)
''',
            r'''import adsk.core, adsk.fusion

def run(_context: str):
    app = adsk.core.Application.get()
    vp = app.activeViewport
    cam = vp.camera
    t = cam.target
    v = t.vectorTo(cam.eye)
    v.scaleBy(0.37)
    e = t.copy(); e.translateBy(v)
    cam.eye = e
    cam.isFitView = False
    vp.camera = cam
    vp.refresh()
    print('eye dist mm', round(t.distanceTo(vp.camera.eye)*10))
''',
        ],
        'screenshot': {'width': 1800, 'height': 700, 'direction': 'current', 'transparentBackground': True},
        'post': {
            'tool': 'inline',
            'code': r'''from PIL import Image, ImageDraw, ImageFont
src = 'shot.png'  # the transparent Fusion screenshot
im = Image.open(src).convert('RGBA')
bg = Image.new('RGBA', im.size, (255, 255, 255, 255)); bg.alpha_composite(im)
img = bg.convert('RGB')
# locate blue part clusters to anchor labels
px = img.load()
cols = [x for x in range(img.width) if any((lambda p: p[2] > 150 and p[0] < 110 and p[1] < 150)(px[x, y]) for y in range(250, 420))]
clusters = []
for x in cols:
    if clusters and x - clusters[-1][1] <= 12: clusters[-1][1] = x
    else: clusters.append([x, x])
clusters = [c for c in clusters if c[1] - c[0] > 15]
print('blue clusters', clusters)
top = 150
img = img.crop((0, top, img.width, 430))
canvas = Image.new('RGB', (img.width, img.height + 70), 'white')
canvas.paste(img, (0, 70))
d = ImageDraw.Draw(canvas)
f = ImageFont.truetype('C:/Windows/Fonts/segoeuib.ttf', 26)
labels = ['Pulley end', 'Carriage (1 top screw)', 'Carriage (2 top screws)', 'Rope elbow (motor side)']
anchors = [((c[0]+c[1])//2, 300 - top + 70) for c in clusters[:4]]
text_x = []
for (ax, ay), lab in zip(anchors, labels):
    w = d.textlength(lab, font=f)
    tx = min(max(ax - w/2, 10), canvas.width - w - 10)
    text_x.append([tx, w, ax, ay, lab])
# spread the two carriage labels apart
if len(text_x) == 4:
    text_x[1][0] = text_x[1][2] - text_x[1][1] - 20
    text_x[2][0] = text_x[2][2] + 20
for tx, w, ax, ay, lab in text_x:
    ty = 20
    d.text((tx, ty), lab, fill=(40, 40, 40), font=f)
    lx = min(max(ax, tx + 10), tx + w - 10)
    d.line([(lx, ty + 36), (ax, ay - 12)], fill=(120, 120, 120), width=2)
canvas.save('C:/Github/Ropener/media/build-guide/15-setup-overview.png', optimize=True)
print(canvas.size)
''',
        },
    },

    '16-long-tubes.png': {
        'rendered': '2026-11-30T23:55Z',
        'template': 'stage2.py',
        'step': {
            'name': '16',
            'show': {
                'Ropener Curtain V2 v17:1+rope-right-angle:1+rope-elbow-bottom:1': 'ctx',
                'Ropener Curtain V2 v17:1+rope-elbow-top (1):1': 'ctx',
                'Ropener Curtain V2 v17:1+Component1407:1': 'new',
                'Ropener Curtain V2 v17:1+Component1407:2': 'new',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):4': 'screw',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):5': 'screw',
            },
            'fade': {'Ropener Curtain V2 v17:1+rope-elbow-top (1):1': 0.3},
            'dir': (-1.0, 0.45, 0.5),
            'zoom': 1.15,
        },
        'screenshot': {'width': 1200, 'height': 900, 'direction': 'current', 'transparentBackground': True},
        'post': {'tool': 'finish'},
    },

    '17-pulley-end.png': {
        'rendered': '2026-11-30T23:56Z',
        'template': 'stage2.py',
        'step': {
            'name': '17',
            'show': {
                'Ropener Curtain V2 v17:1+end-pulley:1+end-pulley-bottom:1': 'ctx',
                'Ropener Curtain V2 v17:1+end-pulley:1+end-pulley-top:1': 'ctx',
                'Ropener Curtain V2 v17:1+tube:1': 'new',
                'Ropener Curtain V2 v17:1+tube:2': 'new',
                'Ropener Curtain V2 v17:1+v623 v1:1': 'bearing',
                'Ropener Curtain V2 v17:1+92095A119_Button Head Hex Drive Screw (1):1': 'screw',
                'Ropener Curtain V2 v17:1+97259A101 (1) (1):3': 'nut',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):3': 'screw',
            },
            'fade': {
                'Ropener Curtain V2 v17:1+end-pulley:1+end-pulley-top:1': 0.3,
                'Ropener Curtain V2 v17:1+end-pulley:1+end-pulley-bottom:1': 0.55,
            },
            'dir': (-1.0, 0.6, -0.45),
            'zoom': 1.1,
        },
        'screenshot': {'width': 1200, 'height': 900, 'direction': 'current', 'transparentBackground': True},
        'post': {'tool': 'finish'},
    },

    # Only the front view. Until 2026-12-02 this was a front/back pair (pair.py ... 'v');
    # the back view was dropped when the carriage back screws moved to the back-tab section.
    '18-carriages-medium.png': {
        'rendered': '2026-12-02T18:13Z',
        'template': 'stage2.py',
        'step': {
            'name': '18',
            'show': {
                'Ropener Curtain V2 v17:1+carriage-bottom-left :1': 'ctx',
                'Ropener Curtain V2 v17:1+carriage-bottom-right:1': 'ctx',
                'Ropener Curtain V2 v17:1+carriage-top-left:1': 'ctx',
                'Ropener Curtain V2 v17:1+carriage-top-right:1': 'ctx',
                'Ropener Curtain V2 v17:1+tube1:1': 'new',
                'Ropener Curtain V2 v17:1+tube1:2': 'new',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):16': 'screw',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):18': 'screw',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):19': 'screw',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):20': 'screw',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):21': 'screw',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):22': 'screw',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):23': 'screw',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):26': 'screw',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):27': 'screw',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):28': 'screw',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):29': 'screw',
            },
            'fade': {
                'Ropener Curtain V2 v17:1+carriage-top-left:1': 0.35,
                'Ropener Curtain V2 v17:1+carriage-top-right:1': 0.35,
            },
            'dir': (-1.0, 0.75, 0.45),
            'zoom': 1.0,
        },
        'screenshot': {'width': 1400, 'height': 900, 'direction': 'current', 'transparentBackground': True},
        'post': {
            'tool': 'finish',
            'note': 'finish.py wrote the intermediate 18-front.png on 2026-11-30T23:56Z; that file was copied here on 2026-12-02T18:13Z',
        },
    },

    '20a-elbow-ziptie.png': {
        'rendered': '2026-12-02T18:36Z',
        'template': 'tools/build-guide/stage.py',
        'step': {
            'name': '20a',
            'show': {
                'Ropener Curtain V2 v17:1+rope-right-angle:1+rope-elbow-bottom:1': 'ctx',
                'Ropener Curtain V2 v17:1+rope-elbow-top (1):1': 'ctx',
                'Ropener Curtain V2 v17:1+Component1407:1': 'natural',
                'Ropener Curtain V2 v17:1+Component1407:2': 'natural',
                'Ropener Curtain V2 v17:1+wall-hook-top:2': 'ctx',
                'Ropener Curtain V2 v17:1+wall-hook-bottom:2': 'ctx',
                'Ropener Curtain V2 v17:1+rod (1):1': 'ctx',
                'Ropener Curtain V2 v17:1+Component1410:1': 'natural',
                'rope-drop:1': 'natural',
                'zip-ties:1': 'new',
            },
            'fade': {'Ropener Curtain V2 v17:1+rod (1):1': 0.3},
            'dir': (-0.9, 0.55, -0.6),
            'focus': [
                'Ropener Curtain V2 v17:1+rope-elbow-top (1):1',
                'Ropener Curtain V2 v17:1+wall-hook-top:2',
            ],
            'zoom': 1.05,
        },
        'screenshot': {'width': 1200, 'height': 900, 'direction': 'current', 'transparentBackground': True},
        'post': {'tool': 'finish'},
    },

    '20b-pulley-ziptie.png': {
        'rendered': '2026-12-02T18:36Z',
        'template': 'tools/build-guide/stage.py',
        'step': {
            'name': '20b',
            'show': {
                'Ropener Curtain V2 v17:1+end-pulley:1+end-pulley-bottom:1': 'ctx',
                'Ropener Curtain V2 v17:1+end-pulley:1+end-pulley-top:1': 'ctx',
                'Ropener Curtain V2 v17:1+v623 v1:1': 'natural',
                'Ropener Curtain V2 v17:1+92095A119_Button Head Hex Drive Screw (1):1': 'natural',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):3': 'natural',
                'Ropener Curtain V2 v17:1+wall-hook-top:1': 'ctx',
                'Ropener Curtain V2 v17:1+wall-hook-bottom:1': 'ctx',
                'Ropener Curtain V2 v17:1+rod:1': 'ctx',
                'Ropener Curtain V2 v17:1+Component1410:1': 'natural',
                'zip-ties:1': 'new',
            },
            'fade': {'Ropener Curtain V2 v17:1+rod:1': 0.3},
            'dir': (-0.85, 0.7, 0.55),
            'focus': [
                'Ropener Curtain V2 v17:1+end-pulley:1+end-pulley-top:1',
                'Ropener Curtain V2 v17:1+wall-hook-top:1',
            ],
            'zoom': 1.05,
        },
        'screenshot': {'width': 1200, 'height': 900, 'direction': 'current', 'transparentBackground': True},
        'post': {'tool': 'finish'},
    },

    # The 'extra_scripts' entry tints the 'Glide tape' appearance light blue. That is a lasting
    # model change (tools/fusion/history/2026-12-01_grommet_curtain_2_glide_tape_colour.py),
    # so it doesn't need re-running on a model that already has it.
    '24-grommet.png': {
        'rendered': '2026-12-01T03:14Z',
        'template': 'stage2.py',
        'step': {
            'name': '24',
            'show': {
                'Ropener Curtain V2 v17:1+rod (1):1': 'ctx',
                'Ropener Curtain V2 v17:1+rod:1': 'ctx',
                'grommet-curtain:1': 'natural',
                'Ropener Curtain V2 v17:1+carriage-bottom-left :1': 'ctx',
                'Ropener Curtain V2 v17:1+carriage-top-left:1': 'ctx',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):23': 'natural',
            },
            'dir': (-0.55, 0.8, 0.5),
            'focus': ['Ropener Curtain V2 v17:1+carriage-top-left:1'],
            'zoom': 4.2,
        },
        'extra': r'''import adsk.core, adsk.fusion
design = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
comp = [o for o in design.rootComponent.occurrences if o.component.name == 'grommet-curtain'][0].component
lib = [l for l in adsk.core.Application.get().materialLibraries if l.name == 'Fusion Appearance Library'][0]
print('tape appearance', comp.bRepBodies.itemByName('glide tape').appearance.name)
''',
        'extra_scripts': [
            r'''import adsk.core, adsk.fusion

def run(_context: str):
    design = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    ap = design.appearances.itemByName('Glide tape')
    for p in ap.appearanceProperties:
        if isinstance(p, adsk.core.ColorProperty) and p.id in ('opaque_albedo', 'generic_diffuse', 'surface_albedo'):
            p.value = adsk.core.Color.create(110, 170, 230, 255); print('tape tinted'); break
    adsk.core.Application.get().activeViewport.refresh()
''',
        ],
        'screenshot': {'width': 1200, 'height': 900, 'direction': 'current', 'transparentBackground': True},
        'post': {
            'tool': 'label',
            'args': {
                'size': 28,
                'labels': [
                    {'text': 'Glide tape on top of the rod', 'at': [740, 790], 'to': [[600, 600]]},
                    {'text': 'Carriage hangs behind', 'at': [800, 240], 'to': [[620, 415]]},
                    {'text': 'the first loop', 'at': [800, 276], 'to': []},
                ],
            },
        },
    },

    '25-backtab.png': {
        'rendered': '2026-12-02T17:25Z',
        'parts': [
            {
                'file': '25-front.png',
                'template': 'stage2.py',
                'step': {
                    'name': '25front',
                    'show': {
                        'Ropener Curtain V2 v17:1+carriage-bottom-left :1': 'ctx',
                        'Ropener Curtain V2 v17:1+carriage-top-left:1': 'ctx',
                        'Ropener Curtain V2 v17:1+carriage-clamp-left:1': 'new',
                        'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):28': 'screw',
                        'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):29': 'screw',
                        'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):23': 'natural',
                        'back-tab:1': 'natural',
                    },
                    'dir': (-0.85, 0.4, -0.6),
                    'focus': ['back-tab:1', 'Ropener Curtain V2 v17:1+carriage-bottom-left :1'],
                    'zoom': 1.05,
                },
                'pre': r'''assert adsk.core.Application.get().activeDocument.name == 'Ropener 1.4.0'
''',
                'screenshot': {
                    'width': 1100,
                    'height': 850,
                    'direction': 'current',
                    'transparentBackground': True,
                },
                'post': {'tool': 'finish'},
            },
            {
                'file': '25-back.png',
                'template': 'stage2.py',
                'step': {
                    'name': '25back',
                    'show': {
                        'Ropener Curtain V2 v17:1+carriage-bottom-left :1': 'ctx',
                        'Ropener Curtain V2 v17:1+carriage-top-left:1': 'ctx',
                        'Ropener Curtain V2 v17:1+carriage-clamp-left:1': 'new',
                        'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):28': 'screw',
                        'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):29': 'screw',
                        'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):23': 'natural',
                        'back-tab:1': 'natural',
                    },
                    'dir': (0.85, 0.35, -0.6),
                    'focus': ['back-tab:1', 'Ropener Curtain V2 v17:1+carriage-bottom-left :1'],
                    'zoom': 1.05,
                },
                'pre': r'''assert adsk.core.Application.get().activeDocument.name == 'Ropener 1.4.0'
''',
                'screenshot': {
                    'width': 1100,
                    'height': 850,
                    'direction': 'current',
                    'transparentBackground': True,
                },
                'post': {'tool': 'finish'},
            },
        ],
        'post': {
            'tool': 'pair',
            'args': {
                'captions': ['Front: tab sits under the toothed jaw', 'Back: two screws tighten the clamp'],
                'vertical': False,
            },
        },
    },

    # 'extra' hides the right ring tie and prints the view positions used for the label leaders.
    '26-ring.png': {
        'rendered': '2026-12-02T18:36Z',
        'template': 'tools/build-guide/stage.py',
        'step': {
            'name': '26',
            'show': {
                'Ropener Curtain V2 v17:1+carriage-bottom-left :1': 'ctx',
                'Ropener Curtain V2 v17:1+carriage-top-left:1': 'ctx',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):23': 'natural',
                'Ropener Curtain V2 v17:1+ring:1': 'natural',
                'ring-zip-ties:1': 'new',
            },
            'dir': (-0.35, -1.0, -0.5),
            'up': (1, 0, 0),
            'focus': ['Ropener Curtain V2 v17:1+carriage-bottom-left :1', 'Ropener Curtain V2 v17:1+ring:1'],
            'zoom': 0.95,
        },
        'extra': r'''app = adsk.core.Application.get()
design = adsk.fusion.Design.cast(app.activeProduct)
comp = [o for o in design.rootComponent.occurrences if o.component.name == 'ring-zip-ties'][0].component
for b in comp.bRepBodies:
    b.isLightBulbOn = not b.name.endswith('right')
vp = app.activeViewport
print('viewport', vp.width, vp.height)
for label, p in (('head', (30.3, 74.9, 44.4)), ('ringwrap', (4.4, 74.9, 44.0)), ('slotA', (18.0, 74.9, 41.3))):
    v = vp.modelToViewSpace(adsk.core.Point3D.create(p[0]/10, p[1]/10, p[2]/10))
    print('VIEW', label, round(v.x), round(v.y))
''',
        'screenshot': {'width': 1520, 'height': 817, 'direction': 'current', 'transparentBackground': True},
        'post': {
            'tool': 'label',
            'args': {
                'size': 28,
                'labels': [
                    {
                        'text': 'Zip-tie head and tail stay on the back',
                        'at': [130, 40],
                        'to': [[667, 143]],
                    },
                    {
                        'text': 'Zip tie goes through both slots',
                        'at': [880, 440],
                        'to': [[686, 330]],
                    },
                    {'text': 'and around the ring', 'at': [880, 478], 'to': []},
                ],
            },
        },
    },

    '27-rope-routing.png': {
        'rendered': '2026-12-01T00:12Z',
        'template': 'stage2.py',
        'step': {
            'name': '27',
            'show': {
                'Ropener Curtain V2 v17:1+carriage-bottom-right:1': 'ctx',
                'Ropener Curtain V2 v17:1+carriage-top-right:1': 'ctx',
                'Ropener Curtain V2 v17:1+tube1:2': 'gray',
                'Ropener Curtain V2 v17:1+Component1410:1': 'rope',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):16': 'screw',
                'Ropener Curtain V2 v17:1+99461A942_Phillips Rounded Head Thread-Forming Screws (2):18': 'screw',
            },
            'fade': {
                'Ropener Curtain V2 v17:1+carriage-top-right:1': 0.22,
                'Ropener Curtain V2 v17:1+carriage-bottom-right:1': 0.35,
                'Ropener Curtain V2 v17:1+tube1:2': 0.4,
            },
            'dir': (-0.75, 0.75, 0.35),
            'focus': [
                'Ropener Curtain V2 v17:1+carriage-top-right:1',
                'Ropener Curtain V2 v17:1+carriage-bottom-right:1',
            ],
            'zoom': 1.25,
        },
        'screenshot': {'width': 1520, 'height': 817, 'direction': 'current', 'transparentBackground': True},
        'post': {
            'tool': 'label',
            'args': {
                'labels': [
                    {
                        'text': 'Top screws clamp the rope ends',
                        'at': [560, 40],
                        'to': [[648, 175], [924, 252]],
                    },
                    {'text': 'Rope end 1', 'at': [480, 700], 'to': [[735, 329]]},
                    {'text': 'Rope end 2', 'at': [880, 700], 'to': [[825, 356]]},
                    {
                        'text': 'Other strand slides through the tube',
                        'at': [20, 610],
                        'to': [[590, 365]],
                    },
                ],
            },
        },
    },

    '28-motor-below-elbow.png': {
        'rendered': '2026-12-02T18:37Z',
        'template': 'tools/build-guide/stage.py',
        'step': {
            'name': '28',
            'show': {
                'Ropener Curtain V2 v17:1+Wall:1': 'ctx',
                'Ropener Curtain V2 v17:1+Window:1': 'natural',
                'Ropener Curtain V2 v17:1+Window (1):1': 'natural',
                'Ropener Curtain V2 v17:1+Window (2):1': 'natural',
                'Ropener Curtain V2 v17:1+rod (1):1': 'ctx',
                'Ropener Curtain V2 v17:1+rod:1': 'ctx',
                'Ropener Curtain V2 v17:1+wall-hook-top:1': 'natural',
                'Ropener Curtain V2 v17:1+wall-hook-bottom:1': 'natural',
                'Ropener Curtain V2 v17:1+wall-hook-top:2': 'natural',
                'Ropener Curtain V2 v17:1+wall-hook-bottom:2': 'natural',
                'Ropener Curtain V2 v17:1+wall-hook-top:4': 'natural',
                'Ropener Curtain V2 v17:1+wall-hook-bottom:4': 'natural',
                'Ropener Curtain V2 v17:1+rope-right-angle:1+rope-elbow-bottom:1': 'ctx',
                'Ropener Curtain V2 v17:1+rope-elbow-top (1):1': 'ctx',
                'Ropener Curtain V2 v17:1+end-pulley:1+end-pulley-bottom:1': 'ctx',
                'Ropener Curtain V2 v17:1+end-pulley:1+end-pulley-top:1': 'ctx',
                'Ropener Curtain V2 v17:1+carriage-bottom-left :1': 'ctx',
                'Ropener Curtain V2 v17:1+carriage-bottom-right:1': 'ctx',
                'Ropener Curtain V2 v17:1+carriage-top-left:1': 'ctx',
                'Ropener Curtain V2 v17:1+carriage-top-right:1': 'ctx',
                'Ropener Curtain V2 v17:1+ring:1': 'natural',
                'Ropener Curtain V2 v17:1+ring:2': 'natural',
                'Ropener Curtain V2 v17:1+Component1410:1': 'rope',
                'rope-drop:1': 'rope',
                'zip-ties:1': 'natural',
                'main-body:1': 'new',
                'outer-body:1': 'new',
                'wall-plate:1': 'new',
                'button:1': 'natural',
                'button:2': 'natural',
                'NEMA 17 v4:6': 'natural',
                'MK8:1': 'natural',
                'arm-left:1': 'new',
                'arm-right:1': 'new',
                'arm-connector:1': 'new',
                '92095A119:1': 'natural',
                '92095A119:2': 'natural',
                '92095A201_Button Head Hex Drive Screw:1': 'natural',
                '92095A201_Button Head Hex Drive Screw:2': 'natural',
                '92095A201_Button Head Hex Drive Screw:3': 'natural',
                '4668K104_Permanently Lubricated 440C Stainless Steel Ball Bearing:1': 'natural',
                '4668K104_Permanently Lubricated 440C Stainless Steel Ball Bearing:2': 'natural',
            },
            'fade': {'Ropener Curtain V2 v17:1+Wall:1': 0.12},
            'dir': (-1.0, 0.12, -0.42),
            'focus': [
                'Ropener Curtain V2 v17:1+rope-elbow-top (1):1',
                'main-body:1',
                'Ropener Curtain V2 v17:1+Window:1',
            ],
            'zoom': 0.95,
        },
        'screenshot': {'width': 1100, 'height': 1000, 'direction': 'current', 'transparentBackground': True},
        'post': {'tool': 'finish'},
    },

    # 'pre' makes sure the Ropener 1.4.0 document is active (another Fusion document was open
    # alongside it); 'extra' (which uses 'app' from 'pre') prints the view positions used for
    # the label leaders. The rope is the 'rope-drop' component; the clamp screw isn't shown.
    '29-rope-to-pulley.png': {
        'rendered': '2026-12-02T17:55Z',
        'template': 'stage2.py',
        'step': {
            'name': '29open',
            'show': {
                'main-body:1': 'ctx',
                'outer-body:1': 'ctx',
                'arm-left:1': 'ctx',
                'arm-right:1': 'ctx',
                'arm-connector:1': 'ctx',
                'MK8:1': 'new',
                '4668K104_Permanently Lubricated 440C Stainless Steel Ball Bearing:1': 'bearing',
                '4668K104_Permanently Lubricated 440C Stainless Steel Ball Bearing:2': 'bearing',
                '92095A119:1': 'natural',
                '92095A119:2': 'natural',
                'rope-drop:1': 'rope',
            },
            'fade': {'arm-left:1': 0.3, 'arm-right:1': 0.3, 'arm-connector:1': 0.3},
            'dir': (-0.55, 0.12, 1.0),
            'focus': ['arm-left:1', 'arm-right:1'],
            'zoom': 1.2,
        },
        'pre': r'''app = adsk.core.Application.get()
prev = app.activeDocument.name
open(__import__('os').path.join(__import__('tempfile').gettempdir(), 'ropener_prev_doc.txt'), 'w').write(prev)
[d for d in app.documents if d.name == 'Ropener 1.4.0'][0].activate()
print('was active:', prev, '| now:', app.activeDocument.name, '| Ropener modified:', app.activeDocument.isModified)
''',
        'extra': r'''vp = app.activeViewport
for label, p in (('hole', (25.8, -979.0, 476.5)), ('wrap', (47.14, -963.4, 476.23)), ('strandR', (51.2, -945.0, 476.23))):
    v = vp.modelToViewSpace(adsk.core.Point3D.create(p[0]/10, p[1]/10, p[2]/10))
    print('VIEW', label, round(v.x), round(v.y))
''',
        'screenshot': {'width': 1520, 'height': 817, 'direction': 'current', 'transparentBackground': True},
        'post': {
            'tool': 'label',
            'args': {
                'size': 28,
                'labels': [
                    {
                        'text': 'Rope wraps around the drive gear,',
                        'at': [1030, 300],
                        'to': [[806, 318]],
                    },
                    {'text': 'between the two bearings', 'at': [1030, 338], 'to': []},
                    {
                        'text': 'Clamp-screw hole stays empty for now:',
                        'at': [40, 730],
                        'to': [[593, 569]],
                    },
                    {'text': 'the rope can only go on with it out', 'at': [40, 768], 'to': []},
                ],
            },
        },
    },

}
