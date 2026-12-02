"""Put two finished images side by side (or stacked with a trailing v), each with a caption.

Usage: py -3.13 pair.py <a.png> <b.png> "<caption a>" "<caption b>" <out.png> [v]
"""
import sys
from PIL import Image, ImageDraw, ImageFont
a_path, b_path, la, lb, dst = sys.argv[1:6]
vertical = len(sys.argv) > 6 and sys.argv[6] == 'v'
a, b = Image.open(a_path), Image.open(b_path)
f = ImageFont.truetype('C:/Windows/Fonts/segoeui.ttf', 30)
pad, top = 30, 50
if vertical:
    w = max(a.width, b.width)
    out = Image.new('RGB', (w, a.height + b.height + 2*top + pad), 'white')
    out.paste(a, ((w - a.width)//2, top)); out.paste(b, ((w - b.width)//2, a.height + pad + 2*top))
    d = ImageDraw.Draw(out)
    for y0, label in ((8, la), (a.height + pad + top + 8, lb)):
        d.text(((w - d.textlength(label, font=f))/2, y0), label, fill=(90, 90, 90), font=f)
else:
    h = max(a.height, b.height)
    out = Image.new('RGB', (a.width + b.width + pad, h + top), 'white')
    out.paste(a, (0, top + (h - a.height)//2)); out.paste(b, (a.width + pad, top + (h - b.height)//2))
    d = ImageDraw.Draw(out)
    for x0, w, label in ((0, a.width, la), (a.width + pad, b.width, lb)):
        d.text((x0 + (w - d.textlength(label, font=f))/2, 8), label, fill=(90, 90, 90), font=f)
if out.width > 1400:
    out = out.resize((1400, round(out.height*1400/out.width)), Image.LANCZOS)
out.save(dst, optimize=True)
print(dst, out.size)
