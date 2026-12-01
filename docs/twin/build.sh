#!/bin/sh
# 重新產生 docs/digital_twin.html (訓練新權重後執行)
cd "$(dirname "$0")/../.." && python3 - <<'PY'
import base64, json
def rd(p,bits):
    o=[]
    for l in open(p):
        v=int(l,16); o.append(v-(1<<bits) if v>=1<<(bits-1) else v)
    return o
w1=rd('fpga/mem/w1.mem',8); b1=rd('fpga/mem/b1.mem',32); w2=rd('fpga/mem/w2.mem',16); b2=rd('fpga/mem/b2.mem',48)[0]
js="const MLP={w1:\"%s\",b1:%s,w2:%s,b2:%d};"%(base64.b64encode(bytes([(v+256)%256 for v in w1])).decode(),json.dumps(b1),json.dumps(w2),b2)
png=base64.b64encode(open('docs/vga_sim_frame.png','rb').read()).decode()
s=open('docs/twin/src.html').read().replace('/*@WEIGHTS@*/',js).replace('@VGA@',png)
open('docs/digital_twin.html','w').write(s); print('wrote docs/digital_twin.html', len(s))
PY
