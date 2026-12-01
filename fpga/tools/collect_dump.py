#!/usr/bin/env python3
"""從 FPGA UART 收集直方圖特徵 (sw_dump=1, sw_label 選擇目前放在平台上的硬幣種類)
   封包: A5 5A label rq4_hi rq4_lo + 512 x uint16 (big-endian) = 1029 bytes
   需要 pyserial:  pip install pyserial
   用法: python3 tools/collect_dump.py /dev/ttyUSB1 dump_penny.bin 30   (收 30 筆)"""
import sys, serial
port, out, n = sys.argv[1], sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 30
s = serial.Serial(port, 115200, timeout=5)
buf = b""; got = 0
with open(out, "ab") as f:
    while got < n:
        buf += s.read(2048)
        while True:
            i = buf.find(b"\xA5\x5A")
            if i < 0 or len(buf) - i < 1029: break
            pkt = buf[i:i + 1029]; buf = buf[i + 1029:]; got += 1
            f.write(pkt)
            rq4 = (pkt[3] << 8) | pkt[4]
            names = ["penny", "nickel", "dime", "quarter"]
            print(f"sample {got}/{n}  label={names[pkt[2] & 3]}  radius={rq4/16:.2f} px  (用來校正 RQ_QUARTER / RQ_NICKEL)")
print("done ->", out)
