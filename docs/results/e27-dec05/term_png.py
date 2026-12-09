#!/usr/bin/env python3
"""Render terminal text to a PNG for the screenshots folder (e27). term_png.py IN.txt OUT.png [title]
Changelog: e27-term-png-2026-12-05a first version."""
import sys
import textwrap
from PIL import Image, ImageDraw, ImageFont

src, out = sys.argv[1], sys.argv[2]
title = sys.argv[3] if len(sys.argv) > 3 else ""
lines = []
for ln in open(src).read().rstrip("\n").split("\n"):
    lines += textwrap.wrap(ln, 118, subsequent_indent="    ") or [""]
try:
    f = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf", 14)
except OSError:
    f = ImageFont.load_default()
lh, pad = 19, 14
top = pad + (lh + 6 if title else 0)
img = Image.new("RGB", (1060, top + lh * len(lines) + pad), "#1e1e1e")
d = ImageDraw.Draw(img)
if title:
    d.text((pad, pad), title, fill="#9cdcfe", font=f)
for i, ln in enumerate(lines):
    col = "#6a9955" if ln.startswith("$") else ("#f48771" if ("A run is going" in ln or "leaked semaphore objects" in ln or "UserWarning" in ln) else "#d4d4d4")
    d.text((pad, top + i * lh), ln, fill=col, font=f)
img.save(out, optimize=True)
print(out)
