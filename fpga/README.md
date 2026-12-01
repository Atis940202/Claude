# FPGA 版影像辨識硬幣分揀機

本目錄把 Cornell ECE5725 (2020 春季) 專題 **"Image Processing Based Coin Sorter"**（yw482 / zl385）
從 Raspberry Pi + Python 完整移植到 FPGA（純 Verilog-2001，不依賴任何廠商 IP）。

- 原專題網頁：<https://courses.ece.cornell.edu/ece5990/ECE5725_Spring2020_Projects/May_18_Demo/Coin%20Sorter/yw482_zl385_Wednesday/index.html>
- 數位孿生網站：`../docs/digital_twin.html`（瀏覽器直接開啟）
- 相容性分析：`../docs/COMPATIBILITY.md`

## 1. 驗證結果

| 項目 | 結果 |
|---|---|
| 全系統模擬 (`sim/tb_coin_sorter.v`) | **PASS**：penny / nickel / dime / quarter 各 1 枚，總額 $0.41，quit 後安全停止並寫入 `exit_PCA9685`，reset 清零 |
| 速度（落下 → 手臂回位） | **0.80–0.94 s / 枚**（原專題時序 ≈2.35 s），見 §4.5 |
| RTL 與 Python golden model 比對 | 32/32 次分類 **逐位元相同** (半徑 rq4 與 MLP logit) |
| UART 特徵傾印 (`sim/tb_dump.v`) | 512-bin 直方圖與 golden 完全一致 |
| PCA9685 I2C | 初始化序列 = Waveshare `PCA9685.py`；OFF 計數 pan 0/60/90/120/180° = 102/239/307/375/512、tilt 20/120° = 148/375 |
| 送幣伺服 PWM | 高電位 1540 µs / 週期 21540 µs（= 原程式 `freq=1000/(1.54+20)`） |
| VGA 畫面 | 與原 `draw()` 座標一致，見 `../docs/vga_sim_frame.png` |
| Yosys 合成 (xc7) | ≈4.6k LUT、2.2k FF、24 RAMB18、23 DSP → Basys 3 (XC7A35T) 綽綽有餘 |

## 2. 檔案

```
rtl/
  coin_sorter_top.v   頂層 (腳位、時脈、CDC、UART log)
  vision.v            dvp_capture / coin_geometry / color_mlp / vision_core
  sorter_ctrl.v       主狀態機 (= start_job + dump_coin + reset + shutdown)
  servo.v             伺服 PWM、送幣伺服、角度→脈寬/PCA9685 計數查表
  i2c.v               I2C 寫入器、PCA9685 控制器、OV7670 SCCB 初始化
  vga_ui.v            640x480 VGA 畫面 (= pygame PiTFT 畫面)
  util.v              去彈跳、ms 時基、CDC、除法器、開根號、UART、BCD
mem/                  MLP 權重 (w1/b1/w2/b2.mem) + 8x16 字型
tools/
  csmodel.py          位元精確 Python 模型 (golden)
  train_mlp.py        訓練 MLPClassifier(lbfgs) 並匯出定點權重
  collect_dump.py     從 FPGA UART 收集訓練特徵
  make_tb_frames.py   產生模擬影格與 golden 結果
  check_sim.py        比對 RTL 模擬與 golden
  gen_font.py         產生字型 ROM
sim/                  testbench + Makefile (Icarus Verilog)
constraints/basys3.xdc
```

## 3. 架構（原程式 → FPGA 模組）

| 原 Python (Raspberry Pi) | FPGA |
|---|---|
| `picamera` 拍照 (JPEG q=100) | OV7670 DVP 串流 → `dvp_capture`，`ov7670_init` 以 SCCB 設為 VGA RGB565 |
| `img[265:-35, 290:-250]` 裁切 | `CROP_X0/X1/Y0/Y1` 參數 |
| `cv2.cvtColor(BGR2GRAY)` | 同 OpenCV 定點係數 `(4899·R + 9617·G + 1868·B + 8192) >> 14` |
| `cv2.HoughCircles(dp=3, minDist=50, param1=250, minR=30, maxR=50)` 取最大圓 | `coin_geometry`：前景分割 + 3 點多數決濾波 → 面積、質心、外框 → 等效半徑 `r = √(A/π)`（1/16 px），圓度檢查取代 Hough 的「是圓」判斷，30 ≤ r ≤ 50 才算有硬幣 |
| `r >= 40 → quarter` | `RQ_QUARTER = 640` |
| `get_hist()`：圓形遮罩、`calcHist 8×8×8`、`normalize` (L2) | `color_mlp`：雙緩衝 512-bin 直方圖 (bin = B[7:5]·64 + G[7:5]·8 + R[7:5])，硬體 L2 範數 |
| `MLPClassifier(solver="lbfgs")` penny 判斷 | `color_mlp`：512→100(ReLU)→1 定點推論，權重 int8/int16 |
| `r > 34.5 → nickel，否則 dime` | `RQ_NICKEL = 552` |
| 連續拍照、累計 3 票、累計 3 次 empty 重啟 | `sorter_ctrl` S_SPIN / S_VOTE，每張影格一票 |
| `dump_coin()` pan → 0.2 s → tilt 120 → 0.5 s → tilt 20 → 0.2 s → pan 90 | S_D_PAN/W1/TILT/UP/W3；`FAST=1` 依伺服行程計算，`FAST=0` 與原程式相同 |
| `RPi.GPIO.PWM(13)`，1.54 ms | `feeder_servo` |
| Waveshare Pan-Tilt HAT (`PCA9685.py`, I2C 0x40) | `pca9685_ctrl`（可直接接原 HAT），另有 `pan_pwm/tilt_pwm` 直接驅動 |
| PiTFT + pygame `draw()` + 觸控 start/reset/quit | `vga_ui`（同座標）+ 三顆實體按鈕（左/中/右 = start/reset/quit） |
| `shutdown()`：做完手上這枚、歸位、`exit_PCA9685()` | `quit_req` → S_HALT，MODE2 ← 0x00 |
| `print()` | UART：每分揀一枚送 `P/N/D/Q\r\n` |
| `thread` 執行緒 | 硬體天生平行 |

## 4. 使用流程

### 4.1 模擬
```bash
sudo apt install iverilog
cd fpga/sim && make          # 全系統模擬 + golden 比對，輸出 vga_frame.ppm
```

### 4.2 合成 (Vivado, Basys 3)
1. 新建專案，加入 `rtl/*.v`，`constraints/basys3.xdc`。
2. 把 `mem/*.mem` 加入專案（Vivado 會把 `$readmemh` 的檔案放進 BRAM 初值）。
3. Top = `coin_sorter_top`。建議把 `cam_xclk` 改由 MMCM 產生 24/25 MHz。
4. 其他板子（DE10-Lite、Arty、Tang …）只需改腳位與 `CLK_HZ`。MLP 權重需 ~410 Kbit BRAM。

### 4.3 校正（換相機後必做）
原專題的半徑門檻（30/34.5/40/50 px）是 Pi Camera V2 在他們機構高度下的像素數。換成 OV7670 後必須重新量：
1. `sw_dump=1`，`sw_label` 設成平台上的硬幣種類，執行 `python3 tools/collect_dump.py /dev/ttyUSB1 dump.bin 30`。
2. 每筆會印出量到的半徑；依四種硬幣的實際半徑分布調整 `RQ_MIN / RQ_NICKEL / RQ_QUARTER / RQ_MAX`（單位 1/16 px）。
3. 調整 `CROP_*` 只框住平台，`FG_TH` 依平台與硬幣的亮度差調整。背景亮度由裁切區外圍 8 px 自動估計。

### 4.4 訓練顏色模型（與原專題相同的 MLP）
若手上還有原專題的 `penny_or_dime_model.sav`，可以直接轉換（標籤 1 = penny、3 = dime 會自動處理）：
```bash
python3 tools/train_mlp.py --sav penny_or_dime_model.sav --out mem
```
但相機換了，顏色分布也會不同，仍建議用 FPGA 的實際特徵重新訓練：
```bash
pip install numpy scikit-learn pillow pyserial
# 推薦: 直接用 FPGA 傾印的特徵 (與硬體完全一致)
python3 tools/train_mlp.py --dumps dump_penny.bin dump_nickel.bin dump_dime.bin dump_quarter.bin --out mem
# 或沿用原專題存的圖片資料夾
python3 tools/train_mlp.py --orig-dirs sample_pic_penny sample_pic_dime --out mem
```
程式會印出浮點精度、定點化後與浮點的一致率，並寫出 `mem/w1.mem b1.mem w2.mem b2.mem`。
目前附的權重是**合成資料**訓練的，只供模擬示範，上板前一定要用真實資料重新訓練。

### 4.5 速度調校（越快越好，以手臂為上限）
預設 `FAST=1`：
- **視覺**：每張影格（30 fps）出一筆結果，偵測 + 3 票約 0.15 s（原專題 1.4–1.6 s）。
- **倒幣**：等待時間依伺服行程計算：pan `|Δ|×MS_PER_DEG + SETTLE_MS`、傾倒 `100°×MS_PER_DEG + COIN_SLIDE_MS`。回程時 tilt 與 pan 同時動作，spinner 同時重啟。
- **防誤判**：硬幣還在滑動（相鄰影格質心移動 > `MOVE_TH`）時回報 unstable，不計票。

上板後的調法：先用預設值，再逐步調小 `MS_PER_DEG`（預設 2 ms/°，SG90 約 1.7–2）、`SETTLE_MS`、`COIN_SLIDE_MS`，直到開始有硬幣掉在貨箱之間，再退一格。
要還原原專題的行為：`FAST=0, SNAP_MS=350`（模擬：`iverilog -DORIG_TIMING ...`）。

## 5. 與原版的差異（誠實說明）

1. **HoughCircles → 面積等效半徑**：在固定平台、單一硬幣的情境下兩者量的是同一件事（硬幣半徑）。完整 3D Hough 累加器（x, y, r）需要數 MB 記憶體，不適合一般 FPGA。若硬幣邊緣與平台對比太低，請加強打光或調整 `FG_TH`。
2. **相機**：Pi Camera V2 (IMX219) 走 MIPI CSI-2，一般 FPGA 板沒有 D-PHY。這裡改用 OV7670 (DVP)。若一定要用 Pi Camera V2，需要有 MIPI 的平台（Kria KV260、Zynq UltraScale+、Lattice CrossLink-NX）＋ CSI-2 RX IP，`dvp_capture` 之後的模組都能沿用。
3. **PiTFT 觸控 → VGA + 按鈕**：版面、文字、按鈕位置都一樣。若要用原 PiTFT (ILI9341 SPI + STMPE610 觸控) 需另寫 SPI LCD 驅動。
4. **速度**：依要求改成越快越好（§4.5），`FAST=0, SNAP_MS=350` 可還原原時序。
5. **quit**：原程式結束 Python；FPGA 進入 `S_HALT`（手上這枚先做完、手臂歸位、`exit_PCA9685`、送幣停止），按系統重置鍵才會重新開始。
6. **兩枚硬幣同時在平台上**：原程式取最大的圓照樣分揀；FPGA 版圓度檢查不通過，判為 empty。
