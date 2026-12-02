"""Tint the 'Glide tape' appearance (created by 2026-12-01_grommet_curtain_1.py)
light blue, RGB (110, 170, 230), so the tape stands out on the rod in the Build
Guide image 24. Appearance-only, but it is a lasting change to the model.

Run on 2026-12-01 03:14 UTC against "Ropener 1.4.0".
One-time build recovered from the session transcript; re-running it on a model
that already has this change may duplicate or fail.
"""
import adsk.core, adsk.fusion

def run(_context: str):
    design = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    ap = design.appearances.itemByName('Glide tape')
    for p in ap.appearanceProperties:
        if isinstance(p, adsk.core.ColorProperty) and p.id in ('opaque_albedo', 'generic_diffuse', 'surface_albedo'):
            p.value = adsk.core.Color.create(110, 170, 230, 255); print('tape tinted'); break
    adsk.core.Application.get().activeViewport.refresh()
