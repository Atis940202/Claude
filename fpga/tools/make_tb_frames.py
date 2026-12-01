#!/usr/bin/env python3
"""產生 testbench 用的相機影格 (320x240 RGB565) 與 golden 預期結果
   frames.mem : 5 張影格 (0 empty, 1 penny, 2 nickel, 3 dime, 4 quarter), 每像素 1 行 16-bit hex
   golden.txt : 每種硬幣的預期 rq4 / cx / cy / area / logit / type"""
import os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import csmodel as cm

W, H = 320, 240
CROP = (40, 280, 20, 220)
memdir = sys.argv[1] if len(sys.argv) > 1 else "mem"
outdir = sys.argv[2] if len(sys.argv) > 2 else "sim"
q = dict(w1=np.array([int(l, 16) for l in open(f"{memdir}/w1.mem")]),
         b1=np.array([int(l, 16) for l in open(f"{memdir}/b1.mem")]),
         w2=np.array([int(l, 16) for l in open(f"{memdir}/w2.mem")]),
         b2=int(open(f"{memdir}/b2.mem").read(), 16), frac=cm.FRAC)
sx = lambda v, b: ((v + (1 << (b - 1))) % (1 << b)) - (1 << (b - 1))
q["w1"] = sx(q["w1"], 8).reshape(-1, 512); q["b1"] = sx(q["b1"], 32)
q["w2"] = sx(q["w2"], 16); q["b2"] = sx(q["b2"], 48)

rng = np.random.default_rng(7)
names = [None, "penny", "nickel", "dime", "quarter"]
lines, gold = [], []
for k, c in enumerate(names):
    img = cm.synth_frame(W, H, c, 160, 120, None, rng=rng, bg=70, noise=3, jitter=False)
    r5, g6, b5 = cm.rgb888_to_565(img)
    for v in ((r5 << 11) | (g6 << 5) | b5).reshape(-1):
        lines.append(f"{int(v):04x}")
    g = cm.hw_geometry(r5, g6, b5, CROP)
    if not g["present"]:
        t, lg = 0, 0
    else:
        hc = cm.hw_hist(r5, g6, b5, g["cx"], g["cy"], g["area"])
        p, lg = cm.hw_mlp(hc, q)
        rq = g["rq4"]
        t = 4 if rq >= 640 else 1 if p else 2 if rq > 552 else 3
    gold.append(f"{k} {c} present={int(g['present'])} rq4={g['rq4']} cx={g['cx']} cy={g['cy']} area={g['area']} logit={lg} type={t}")
open(f"{outdir}/frames.mem", "w").write("\n".join(lines) + "\n")
open(f"{outdir}/golden.txt", "w").write("\n".join(gold) + "\n")
print("\n".join(gold))
