#!/usr/bin/env python3
"""比對 RTL 模擬輸出的 vision logit 與 Python golden model (bit-accurate)"""
import re, sys
log = open(sys.argv[1]).read(); gold = open(sys.argv[2]).read()
g = {}
for m in re.finditer(r"rq4=(\d+) cx=(\d+) cy=(\d+) area=(\d+) logit=(-?\d+)", gold):
    g[int(m.group(4))] = (int(m.group(1)), int(m.group(5)))
ok = bad = 0
lines = log.splitlines()
stale = {i - 1 for i, l in enumerate(lines) if "coin left platform" in l}
for i, l in enumerate(lines):
    m = re.search(r"vision: rq4=(\d+) .*? area=(\d+) logit=(-?\d+)", l)
    if not m or i in stale: continue
    rq, area, lg = int(m.group(1)), int(m.group(2)), int(m.group(3))
    if area in g:
        if g[area] == (rq, lg): ok += 1
        else: bad += 1; print("MISMATCH", rq, area, lg, "expected", g[area])
print(f"golden-model check: {ok} matched, {bad} mismatched")
sys.exit(1 if bad or not ok else 0)
