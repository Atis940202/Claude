#!/usr/bin/env python3
"""
訓練 penny / 非 penny 顏色模型 (與原專案相同: MLPClassifier(solver='lbfgs'), 8x8x8 直方圖)
並匯出 FPGA 用定點權重 (mem/*.mem)

資料來源 (可混用):
  --orig-dirs sample_pic_penny sample_pic_dime   原專案儲存的 coin 截圖 (penny 目錄名含 'penny')
  --dumps dump1.bin dump2.bin                    FPGA sw_dump=1 時 UART 傾印的特徵 (推薦: 與硬體完全一致)
  --synthetic N                                  產生 N 張合成資料 (僅供示範/模擬)
  --sav penny_or_dime_model.sav                  直接匯出原專題已訓練好的模型 (不重新訓練)

用法:  python3 tools/train_mlp.py --synthetic 400 --out mem
"""
import argparse, glob, os, pickle, sys
import numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import csmodel as cm
from sklearn.neural_network import MLPClassifier
from sklearn.model_selection import train_test_split

def load_dumps(paths):
    X, y = [], []
    for p in paths:
        b = open(p, "rb").read()
        i = 0
        while True:
            i = b.find(b"\xA5\x5A", i)
            if i < 0 or i + 5 + 1024 > len(b): break
            tag = b[i + 2]
            h = np.frombuffer(b[i + 5:i + 5 + 1024], dtype=">u2").astype(np.int64)
            X.append(cm.l2(h)); y.append("penny" if tag == 0 else "silver")
            i += 5 + 1024
    return X, y

def load_orig(dirs):
    from PIL import Image
    X, y = [], []
    for d in dirs:
        lab = "penny" if "penny" in d.lower() else "silver"
        for f in sorted(glob.glob(os.path.join(d, "*"))):
            try: im = np.array(Image.open(f).convert("RGB"))
            except Exception: continue
            X.append(cm.orig_get_hist(im[..., ::-1])); y.append(lab)   # RGB -> BGR
    return X, y

def synth(n, seed=1):
    rng = np.random.default_rng(seed)
    X, y = [], []
    coins = list(cm.COLORS)
    for k in range(n):
        c = coins[k % 4]
        r = cm.RADII[c] * rng.uniform(0.95, 1.05)
        img = cm.synth_frame(120, 120, c, 60 + rng.integers(-3, 4), 60 + rng.integers(-3, 4), r,
                             rng=rng, bg=int(rng.integers(40, 70)))
        r5, g6, b5 = cm.rgb888_to_565(img)
        g = cm.hw_geometry(r5, g6, b5, (5, 115, 5, 115))
        if not g["present"]: continue
        h = cm.hw_hist(r5, g6, b5, g["cx"], g["cy"], g["area"])
        X.append(cm.l2(h)); y.append("penny" if c == "penny" else "silver")
    return X, y

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--orig-dirs", nargs="*", default=[])
    ap.add_argument("--dumps", nargs="*", default=[])
    ap.add_argument("--synthetic", type=int, default=0)
    ap.add_argument("--hidden", type=int, default=cm.H_DEFAULT)
    ap.add_argument("--out", default="mem")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--sav", help="原專題的 penny_or_dime_model.sav")
    a = ap.parse_args()
    if a.sav:
        try:
            clf = pickle.load(open(a.sav, "rb"))
        except Exception:
            clf = pickle.load(open(a.sav, "rb"), encoding="latin1")   # Python 2 產生的 pickle
        print("classes:", list(clf.classes_), " hidden:", clf.coefs_[0].shape[1])
        q = cm.quantize(clf); os.makedirs(a.out, exist_ok=True); cm.write_mem(q, a.out)
        if clf.coefs_[0].shape[1] != cm.H_DEFAULT:
            print(f"注意: 隱藏層 {clf.coefs_[0].shape[1]} 個, 合成時請設定 parameter H")
        print(f"wrote {a.out}/w1.mem b1.mem w2.mem b2.mem"); return
    X, y = [], []
    for fn, arg in ((load_orig, a.orig_dirs), (load_dumps, a.dumps)):
        if arg:
            xx, yy = fn(arg); X += xx; y += yy
    if a.synthetic: xx, yy = synth(a.synthetic); X += xx; y += yy
    if not X: ap.error("沒有訓練資料")
    X = np.array(X); y = np.array(y)
    print(f"samples: {len(y)}  penny={np.sum(y=='penny')}  silver={np.sum(y!='penny')}")
    Xtr, Xte, ytr, yte = train_test_split(X, y, test_size=0.25, random_state=a.seed, stratify=y)
    clf = MLPClassifier(solver="lbfgs", hidden_layer_sizes=(a.hidden,), random_state=a.seed, max_iter=2000)
    clf.fit(Xtr, ytr)
    print(f"float accuracy (test): {clf.score(Xte, yte)*100:.2f}%")
    q = cm.quantize(clf)
    # 量化後比對: 需要原始計數, L2 後的向量乘以常數不影響 (硬體自行正規化)
    agree = 0; correct = 0
    for xv, yv in zip(Xte, yte):
        hc = np.round(xv * 4000).astype(np.int64)        # 還原為近似計數
        p, _ = cm.hw_mlp(hc, q)
        pf = clf.predict([xv])[0] == "penny"
        agree += (p == pf); correct += (p == (yv == "penny"))
    print(f"fixed-point vs float agreement: {agree/len(yte)*100:.2f}%   fixed-point accuracy: {correct/len(yte)*100:.2f}%")
    os.makedirs(a.out, exist_ok=True)
    pickle.dump(clf, open(os.path.join(a.out, "penny_or_dime_model.sav"), "wb"))
    cm.write_mem(q, a.out)
    print(f"wrote {a.out}/w1.mem b1.mem w2.mem b2.mem  (s1={q['s1']:.3f} s2={q['s2']:.3f})")

if __name__ == "__main__":
    main()
