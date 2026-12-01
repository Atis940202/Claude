#!/usr/bin/env python3
"""產生 8x16 點陣字型 ROM (ASCII 32..127) -> mem/font8x16.mem
   每字 16 列, 每列 1 byte, bit7 = 最左像素。用於 vga_ui.v"""
import sys
from PIL import Image, ImageDraw, ImageFont
font_path = sys.argv[1] if len(sys.argv) > 1 else "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf"
out = sys.argv[2] if len(sys.argv) > 2 else "mem/font8x16.mem"
f = ImageFont.truetype(font_path, 13)
lines = []
for c in range(32, 128):
    im = Image.new("L", (8, 16), 0)
    d = ImageDraw.Draw(im)
    bbox = f.getbbox(chr(c))
    w = bbox[2] - bbox[0]
    d.text(((8 - w) // 2 - bbox[0], -2), chr(c), font=f, fill=255)
    px = im.load()
    for y in range(16):
        v = 0
        for x in range(8):
            if px[x, y] >= 110:
                v |= 0x80 >> x
        lines.append(f"{v:02x}")
open(out, "w").write("\n".join(lines) + "\n")
print("wrote", out, len(lines), "rows")
