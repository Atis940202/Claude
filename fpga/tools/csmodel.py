"""
csmodel.py - FPGA 硬幣分揀機的位元精確 (bit-accurate) Python 模型
  * hw_geometry()  : 對應 rtl/vision.v coin_geometry
  * hw_hist()      : 對應 color_mlp 的直方圖 (RGB565, 圓形遮罩)
  * orig_get_hist(): 原 Python 專案 get_hist() 的 numpy 版 (cv2.calcHist 8x8x8 + L2 normalize)
  * hw_mlp()       : 對應 color_mlp 定點數推論
  * quantize()     : sklearn MLPClassifier -> 定點權重
"""
import numpy as np

H_DEFAULT = 100
FRAC = 8

# ------------------------------------------------------------------ 影像
def rgb888_to_565(img):
    """img: HxWx3 uint8 (R,G,B) -> (r5,g6,b5)"""
    img = img.astype(np.uint16)
    return img[..., 0] >> 3, img[..., 1] >> 2, img[..., 2] >> 3

def gray_from_565(r5, g6, b5):
    r5, g6, b5 = (np.asarray(v, dtype=np.int64) for v in (r5, g6, b5))
    r8 = (r5 << 3) | (r5 >> 2); g8 = (g6 << 2) | (g6 >> 4); b8 = (b5 << 3) | (b5 >> 2)
    return (r8 * 4899 + g8 * 9617 + b8 * 1868 + 8192) >> 14

def hw_geometry(r5, g6, b5, crop, fg_th=40, bg_level=None, rq_min=30*16, rq_max=50*16,
                circ_lo=66, circ_hi=92):
    x0, x1, y0, y1 = crop
    gray = gray_from_565(r5, g6, b5)
    if bg_level is None:  # 硬體用前一張影格裁切區外圍 8px 環帶的平均; 靜態畫面時等同本張
        B = 8
        n = (x1 - x0) * (y1 - y0) - (x1 - x0 - 2 * B) * (y1 - y0 - 2 * B)
        recip = (1 << 32) // n
        tot = int(gray[y0:y1, x0:x1].sum()) - int(gray[y0 + B:y1 - B, x0 + B:x1 - B].sum())
        bg_level = (tot * recip) >> 32
    fg = np.zeros_like(gray, dtype=bool)
    fg[y0:y1, x0:x1] = np.abs(gray[y0:y1, x0:x1] - bg_level) > fg_th
    # 水平 3 點多數決 (左右鄰居在影格內任一處; 裁切外為 0)
    left = np.zeros_like(fg); left[:, 1:] = fg[:, :-1]
    right = np.zeros_like(fg); right[:, :-1] = fg[:, 1:]
    maj = (left & fg) | (fg & right) | (left & right)
    inc = np.zeros_like(fg); inc[y0:y1, x0:x1] = True
    m = maj & inc
    a = int(m.sum())
    a_cap = (rq_max * rq_max * 355) // (113 * 256) * 2
    res = dict(area=a, bg=bg_level, present=False, rq4=0, cx=0, cy=0)
    if a == 0 or a > a_cap:
        res["rq4"] = 0 if a == 0 else 0xFFF
        return res
    ys, xs = np.nonzero(m)
    cx = int(xs.sum()) // a; cy = int(ys.sum()) // a
    rq4 = int(np.floor(np.sqrt((a * 28928) // 355)))
    rq4 = min(rq4, 0xFFF)
    w = xs.max() - xs.min() + 1; h = ys.max() - ys.min() + 1
    circ = (a * 100 >= circ_lo * w * h) and (a * 100 <= circ_hi * w * h) and abs(w - h) * 4 <= max(w, h)
    res.update(cx=cx, cy=cy, rq4=rq4, present=bool(circ and rq_min <= rq4 <= rq_max), w=int(w), h=int(h))
    return res

def hw_hist(r5, g6, b5, cx, cy, area):
    Hh, Ww = r5.shape
    yy, xx = np.mgrid[0:Hh, 0:Ww]
    d2 = (xx - cx) ** 2 + (yy - cy) ** 2
    mask = d2 * 355 <= area * 113
    r5, g6, b5 = (np.asarray(v, dtype=np.int64) for v in (r5, g6, b5))
    idx = ((b5 >> 2) << 6) | ((g6 >> 3) << 3) | (r5 >> 2)
    return np.bincount(idx[mask].astype(np.int64), minlength=512).astype(np.int64)

def orig_get_hist(img_bgr):
    """與原專案相同: 方形 coin 截圖, 半徑 min(w,h)/2 圓形遮罩, 8x8x8 BGR 直方圖, L2 正規化"""
    h, w = img_bgr.shape[:2]
    yy, xx = np.mgrid[0:h, 0:w]
    r = min(w, h) // 2
    mask = (xx - w // 2) ** 2 + (yy - h // 2) ** 2 <= r * r
    px = img_bgr[mask].astype(np.int64) >> 5
    idx = px[:, 0] * 64 + px[:, 1] * 8 + px[:, 2]
    hist = np.bincount(idx, minlength=512).astype(np.float64)
    n = np.linalg.norm(hist)
    return hist / n if n else hist

def l2(hcounts):
    h = np.asarray(hcounts, dtype=np.float64)
    n = np.linalg.norm(h)
    return h / n if n else h

# ------------------------------------------------------------------ MLP
def is_penny_label(c):
    """原程式標籤: PENNY_TYPE = 1, DIME_TYPE = 3；本工具: 'penny' / 'silver'"""
    return str(c).lower() == "penny" or str(c) == "1"

def positive_is_penny(clf):
    return is_penny_label(clf.classes_[1])

def quantize(clf, frac=FRAC):
    W1 = clf.coefs_[0].T.astype(np.float64)        # (H,512)
    b1 = clf.intercepts_[0].astype(np.float64)
    W2 = clf.coefs_[1][:, 0].astype(np.float64)    # (H,)
    b2 = float(clf.intercepts_[1][0])
    if not positive_is_penny(clf):
        W2, b2 = -W2, -b2
    s1 = 127.0 / np.max(np.abs(W1))
    s2 = 32767.0 / max(np.max(np.abs(W2)), 1e-12)
    q = dict(
        w1=np.clip(np.round(W1 * s1), -127, 127).astype(np.int64),
        b1=np.round(b1 * s1 * (1 << frac)).astype(np.int64),
        w2=np.clip(np.round(W2 * s2), -32767, 32767).astype(np.int64),
        b2=int(round(b2 * s1 * (1 << frac) * s2)),
        s1=s1, s2=s2, frac=frac)
    assert np.all(np.abs(q["b1"]) < 2**31), "b1 溢位: 降低 FRAC"
    return q

def isqrt(n):
    return int(np.floor(np.sqrt(n))) if n < 2**52 else int(__import__("math").isqrt(n))

def hw_mlp(hcounts, q, norm_l2=True):
    """bit-accurate 對應 color_mlp: 回傳 (is_penny, logit)"""
    h = np.asarray(hcounts, dtype=np.int64)
    sumsq = int((h * h).sum()) & 0xFFFFFFFF
    root = isqrt(sumsq)
    norm = (root if root else 1) if norm_l2 else 1
    out = 0
    for j in range(q["w1"].shape[0]):
        acc = int((q["w1"][j] * h).sum())
        acc = ((acc + 2**31) % 2**32) - 2**31          # 32-bit signed
        mag = (abs(acc) << q["frac"]) & 0xFFFFFFFF
        z = mag // norm
        z = -z if acc < 0 else z
        zb = z + int(q["b1"][j])
        zb = ((zb + 2**31) % 2**32) - 2**31
        a = 0 if zb < 0 else zb
        out += a * int(q["w2"][j])
    logit = out + q["b2"]
    logit = ((logit + 2**47) % 2**48) - 2**47
    return logit > 0, logit

def write_mem(q, outdir):
    import os
    os.makedirs(outdir, exist_ok=True)
    def hx(v, bits):
        return format(int(v) & ((1 << bits) - 1), "0%dx" % (bits // 4))
    with open(f"{outdir}/w1.mem", "w") as f:
        for v in q["w1"].reshape(-1): f.write(hx(v, 8) + "\n")
    with open(f"{outdir}/b1.mem", "w") as f:
        for v in q["b1"]: f.write(hx(v, 32) + "\n")
    with open(f"{outdir}/w2.mem", "w") as f:
        for v in q["w2"]: f.write(hx(v, 16) + "\n")
    with open(f"{outdir}/b2.mem", "w") as f:
        f.write(hx(q["b2"], 48) + "\n")

# ------------------------------------------------------------------ 合成資料
COLORS = {  # (R,G,B) 平均色, 會加入亮度/色偏/紋理/反光
    "penny":   (185, 115, 75),
    "nickel":  (170, 170, 168),
    "dime":    (182, 182, 186),
    "quarter": (176, 176, 178),
}
RADII = {"penny": 34.0, "nickel": 37.5, "dime": 32.0, "quarter": 43.0}   # 原專案像素尺度

def synth_frame(W, H, coin=None, cx=None, cy=None, r=None, rng=None, bg=70, noise=4, jitter=True):
    rng = rng or np.random.default_rng(0)
    img = np.full((H, W, 3), bg, dtype=np.float64)
    img += rng.normal(0, noise, size=(H, W, 1))
    if coin:
        base = np.array(COLORS[coin], dtype=np.float64)
        if jitter:
            base = base * rng.uniform(0.85, 1.1) + rng.normal(0, 6, 3)
        r = r if r is not None else RADII[coin]
        cx = W // 2 if cx is None else cx; cy = H // 2 if cy is None else cy
        yy, xx = np.mgrid[0:H, 0:W]
        d = np.sqrt((xx - cx) ** 2 + (yy - cy) ** 2)
        inside = d <= r
        tex = rng.normal(0, 10, size=(H, W, 1))
        shade = 1.0 + 0.25 * np.clip(1 - np.sqrt((xx - cx + r / 3) ** 2 + (yy - cy + r / 3) ** 2) / r, 0, 1)[..., None]
        coin_img = base * shade + tex
        img = np.where(inside[..., None], coin_img, img)
    return np.clip(img, 0, 255).astype(np.uint8)
