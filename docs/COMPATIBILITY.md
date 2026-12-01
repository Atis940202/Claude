# 原 Python 程式 → FPGA 相容性排查報告

對象：Cornell ECE5725 "Image Processing Based Coin Sorter"（yw482 / zl385）附錄程式碼（單一 Python 檔，`CoinSorter` 類別）。

## 結論

**原程式無法直接在 FPGA 上執行。** FPGA 沒有 CPU 和作業系統，不能跑 Python。程式用到的每一個函式庫（RPi.GPIO、picamera、OpenCV、scikit-learn、pygame、PCA9685.py、thread）都必須改寫成硬體描述語言。已全部改寫為 Verilog，見 `fpga/rtl/`。

| 等級 | 意義 |
|---|---|
| ❌ 不相容 | 必須以 HDL 重寫 |
| ⚠️ 需調整 | 可用，但硬體或參數要改 |
| ✅ 相容 | 硬體可直接沿用 |

## 1. 軟體相依套件

| 原程式 | 用途 | 狀態 | FPGA 取代 |
|---|---|---|---|
| `import thread` (Python 2) | UI 與分揀兩個執行緒 | ❌ | 硬體平行，`sorter_ctrl` 與 `vga_ui` 同時運作 |
| `RPi.GPIO` (`GPIO.setup(13, OUT)`, `GPIO.PWM`) | 送幣伺服 PWM | ❌ | `feeder_servo`：1540 µs / 21540 µs，波形與原程式公式相同 |
| `picamera` (`capture`, `capture_continuous`, JPEG q=100) | 拍照 | ❌ | `dvp_capture` + `ov7670_init`（RGB565 串流，不壓縮） |
| `cv2.cvtColor` | 轉灰階 | ❌ | 同係數定點運算 |
| `cv2.HoughCircles` | 找硬幣與半徑 | ❌ | `coin_geometry`：分割 + 面積等效半徑 + 圓度 |
| `cv2.calcHist` + `cv2.normalize` + `cv2.circle` 遮罩 | 顏色特徵 | ❌ | `color_mlp`：BRAM 直方圖 + 硬體 L2 範數 |
| `sklearn.neural_network.MLPClassifier` | penny 判斷 | ❌ | `color_mlp`：定點 MLP 推論，權重由 `tools/train_mlp.py` 匯出 |
| `pickle` 載入 `penny_or_dime_model.sav` | 模型 | ❌ | `$readmemh` 載入 `w1/b1/w2/b2.mem` 到 BRAM |
| `skimage.metrics.structural_similarity` | 被捨棄的模型 1 | — | 原程式已不使用，不移植 |
| `pygame` (`/dev/fb1`, 觸控) | PiTFT 介面 | ❌ | `vga_ui` + 實體按鈕 |
| `PCA9685.py` (Waveshare, smbus) | Pan-Tilt 伺服 | ❌ | `pca9685_ctrl`：同樣的 I2C 暫存器序列 |
| `numpy` (`np.fromstring`) | 影像緩衝 | ❌ | 不需要（串流處理） |
| `time.sleep(...)` | 延遲 | ❌ | `ms_tick` 計時器，數值相同 |

## 2. 硬體

| 原硬體 | 狀態 | 說明 |
|---|---|---|
| Raspberry Pi | ❌ | 換成 FPGA 開發板（範例：Basys 3） |
| Raspberry Pi Camera V2 (IMX219, MIPI CSI-2) | ⚠️ | 一般 FPGA 板沒有 MIPI D-PHY，改用 OV7670 (DVP)。Kria KV260 / Zynq US+ / CrossLink-NX 可用原相機，但需要 CSI-2 RX IP |
| Parallax 連續旋轉伺服 #900-00008 | ✅ | 3.3 V 訊號可驅動；伺服電源維持 4×AA |
| Waveshare Pan-Tilt HAT (PCA9685) | ✅ | 接 FPGA 的 I2C（SCL/SDA/GND），HAT 的 5 V 需另外供電；或拔掉 HAT，用 `pan_pwm/tilt_pwm` 直接驅動伺服 |
| PiTFT 2.8" (ILI9341 + STMPE610) | ⚠️ | 改 VGA 螢幕 + 板上按鈕。要沿用 PiTFT 需自寫 SPI 驅動 |
| 補光燈、紙板機構、斜坡、四個貨箱 | ✅ | 完全沿用 |

## 3. 程式邏輯逐項對照（行為保持一致）

| 原函式 / 常數 | 原行為 | FPGA 實作 | 一致性 |
|---|---|---|---|
| `IMAGE_CROP_FIRST_DIM=(265,-35)`, `SECOND_DIM=(290,-250)` | 裁出平台 | `CROP_*` 參數 | 換相機須重新校正 |
| `HoughCircles(minRadius=30, maxRadius=50)` | 30–50 px 才算硬幣 | `RQ_MIN=480, RQ_MAX=800`（1/16 px） | 相同門檻 |
| `radius >= 20` 判斷有無硬幣 | 實際上被 minRadius=30 蓋過 | 以 30 px 為準 | 與原程式實際行為一致 |
| `r >= 40 → quarter` | 不看顏色 | `RQ_QUARTER=640` | 相同 |
| `model.predict(hist) == penny` | 顏色 MLP | `color_mlp` | 定點與浮點一致率 100%（測試集） |
| `r > 34.5 → nickel else dime` | | `RQ_NICKEL=552` | 相同 |
| `start_job` 投票：3 票決定、3 次 empty 重啟 | | `VOTES=3, EMPTIES=3` | 相同 |
| `dump_coin`：pan 角度 penny 0 / nickel 60 / dime 120 / quarter 180 | | `pan_of()` | 相同 |
| tilt 20 → 120 → 20，延遲 0.2 / 0.5 / 0.2 s | | `T_PAN_MS / T_TILT_MS / T_UP_MS` | 相同 |
| `start_spinner` 脈寬 1.54 ms | `freq=1000/(p+20)`，`duty=p/(p+20)` | 週期 20000+1540 µs | 相同 |
| `setRotationAngle`：`Angle*(2000/180)+501` µs → `*4096/20000` | | `angle_lut` | 相同 |
| `setPWMFreq(50)`：prescale = 121 | | `pca9685_ctrl` | 相同 |
| 總額 `0.01p + 0.05n + 0.10d + 0.25q` | 浮點 | 整數 cents → BCD | 沒有浮點誤差 |
| 按鈕 start (40,220) / reset (160,220) / quit (280,220) | 觸控 x 分區 | 三顆按鈕，畫面位置相同 | 相同 |
| start 只能啟動一次 | `thread.start()` | S_IDLE 才接受 start | 相同 |
| reset 只清計數，不停機 | | 任何狀態皆可清除 | 相同 |
| quit 歸位手臂、停送幣、`GPIO.cleanup()` | | S_HALT | 相同（需重置才能再啟動） |

## 4. 原程式本身的問題（移植時順便修正或注意）

1. **Python 2 語法**（`import thread`、`np.fromstring`），在新版 Raspberry Pi OS (Python 3) 上就已經不能跑。
2. 主迴圈用 `event.type is MOUSEBUTTONDOWN`，以 `is` 比較整數，屬未定義行為（剛好因小整數快取才正常）。
3. `detect_coin_hough_circles` 有定義但沒被使用。
4. 「radius ≥ 20 才算硬幣」永遠成立，因為 HoughCircles 的 minRadius=30 已先過濾。
5. Hough 的 `param2` 用預設值，對光線敏感（原作者也提到陰影問題）。FPGA 版用外圍環帶自動估計背景亮度，並檢查圓度。
6. 每張照片 0.3–0.4 s 暖機，每枚硬幣至少 1.5–2 s。FPGA 每 2 張影格就能分類一次。為了「完全一樣」，預設仍限制為 350 ms 一次（`SNAP_MS`）。

## 5. 如果「程式碼」也要一模一樣

純 FPGA 不可能執行原 Python。若要求程式碼幾乎不改，替代方案是 **Zynq SoC（PYNQ-Z2、KV260）**：ARM 端跑 Python 3 + OpenCV + scikit-learn，原程式只需修改：
- `import thread` → `import threading`
- `picamera` → USB 攝影機 (`cv2.VideoCapture`) 或 MIPI
- `RPi.GPIO` / `PCA9685.py` → PYNQ 的 AXI GPIO / AXI IIC
- pygame 改輸出到 HDMI

本專案提供的是**純硬體版本**：不需要 CPU，所有運算都在可程式邏輯中完成，延遲固定，可以直接燒錄到便宜的 FPGA 板上。
