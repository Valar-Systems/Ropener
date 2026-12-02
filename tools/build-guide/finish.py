"""Composite a transparent Fusion screenshot on white, crop to the content (40 px margin), max 1000 px wide.

Usage: py -3.13 finish.py <screenshot.png> <out.png>
"""
import sys
from PIL import Image
src, dst = sys.argv[1], sys.argv[2]
im = Image.open(src).convert('RGBA')
bg = Image.new('RGBA', im.size, (255, 255, 255, 255))
bg.alpha_composite(im)
rgb = bg.convert('RGB')
# crop to content (anything not near-white) with a margin
gray = rgb.convert('L').point(lambda v: 255 if v < 246 else 0)
box = gray.getbbox()
m = 40
box = (max(0, box[0]-m), max(0, box[1]-m), min(rgb.width, box[2]+m), min(rgb.height, box[3]+m))
out = rgb.crop(box)
if out.width > 1000:
    out = out.resize((1000, round(out.height * 1000 / out.width)), Image.LANCZOS)
out.save(dst, optimize=True)
print(dst, out.size)
