"""Like finish.py, plus text labels with leader lines (max 1200 px wide).

Usage: py -3.13 label.py <screenshot.png> <out.png> <json spec>
spec: {"size": 28, "labels": [{"text": "...", "at": [x, y], "to": [[px, py], ...]}]}
"at" is the text top-left and "to" the points the leaders end on, both in screenshot pixels.
Take the screenshot at the viewport size so viewport.modelToViewSpace() gives those pixels.
"""
import sys, json
from PIL import Image, ImageDraw, ImageFont
src, dst, spec = sys.argv[1], sys.argv[2], json.loads(sys.argv[3])
im = Image.open(src).convert('RGBA')
bg = Image.new('RGBA', im.size, (255, 255, 255, 255)); bg.alpha_composite(im)
img = bg.convert('RGB')
d = ImageDraw.Draw(img)
f = ImageFont.truetype('C:/Windows/Fonts/segoeuib.ttf', spec.get('size', 30))
for lab in spec['labels']:
    tx, ty = lab['at']
    w = d.textlength(lab['text'], font=f)
    d.text((tx, ty), lab['text'], fill=(40, 40, 40), font=f)
    for (px, py) in lab['to']:
        sx = min(max(px, tx + 8), tx + w - 8)
        sy = ty + 40 if py > ty else ty - 4
        d.line([(sx, sy), (px, py)], fill=(110, 110, 110), width=3)
        d.ellipse([px - 5, py - 5, px + 5, py + 5], fill=(110, 110, 110))
gray = img.convert('L').point(lambda v: 255 if v < 246 else 0)
x0, y0, x1, y1 = gray.getbbox(); m = 30
img = img.crop((max(0, x0-m), max(0, y0-m), min(img.width, x1+m), min(img.height, y1+m)))
if img.width > 1200:
    img = img.resize((1200, round(img.height*1200/img.width)), Image.LANCZOS)
img.save(dst, optimize=True); print(dst, img.size)
