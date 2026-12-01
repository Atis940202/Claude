# 原 Python 程式 → FPGA 相容性排查報告

對象：Cornell ECE5725 "Image Processing Based Coin Sorter"（yw482 / zl385）的完整原始碼（單一 Python 2 檔，`CoinSorter` 類別，約 330 行），逐函式比對。

## 結論

**原程式無法直接在 FPGA 上執行。** FPGA 沒有 CPU 和作業系統，不能跑 Python。程式用到的每一個函式庫都必須改寫成硬體電路。已全部改寫成 Verilog，見 `fpga/rtl/`。分揀邏輯、票數、角度、PWM 與畫面版面都與原程式一致。唯一刻意改變的是**速度**：依你的要求以手臂的物理速度為上限，改成越快越好（`FAST=1`）。設 `FAST=0, SNAP_MS=350` 可以還原原專題的時序。

| 等級 | 意義 |
|---|---|
| ❌ 不相容 | 必須以 HDL 重寫 |
| ⚠️ 需調整 | 可用，但硬體或參數要改 |
| ✅ 相容 | 硬體可直接沿用 |

## 1. import 逐項

| 原程式 | 用途 | 狀態 | FPGA 取代 |
|---|---|---|---|
| `import thread`, `threading` | UI 主迴圈 + `start_sorter` 執行緒 | ❌ | 硬體平行：`sorter_ctrl`、`vision_core`、`vga_ui` 同時運作 |
| `RPi.GPIO`（`GPIO.setup(13, OUT)`, `GPIO.PWM`） | 送幣伺服 | ❌ | `feeder_servo` |
| `picamera.PiCamera`（`capture_continuous`, JPEG q=100） | 拍照 | ❌ | `dvp_capture` + `ov7670_init`（RGB565 串流，不壓縮、不解碼） |
| `cv2.imdecode`, `np.fromstring` | JPEG 解碼 | ❌ | 不需要 |
| `cv2.cvtColor(BGR2GRAY)` | 灰階 | ❌ | 同 OpenCV 定點係數 |
| `cv2.HoughCircles(dp=3, minDist=50, param1=250, minRadius=30, maxRadius=50)` | 找硬幣 | ❌ | `coin_geometry` |
| `cv2.circle` 遮罩 + `cv2.calcHist` + `cv2.normalize` | `get_hist` | ❌ | `color_mlp` 直方圖 + 硬體 L2 範數 |
| `sklearn MLPClassifier(solver="lbfgs")`, `pickle` | penny 判斷 | ❌ | `color_mlp` 定點推論；`train_mlp.py --sav` 可直接轉換原 `penny_or_dime_model.sav` |
| `pygame`（`/dev/fb1`, TSLIB 觸控） | PiTFT | ❌ | `vga_ui` + 三顆按鈕 |
| `PCA9685`（Waveshare） | Pan-Tilt HAT | ❌ | `pca9685_ctrl` |
| `time.sleep` | 延遲 | ❌ | `ms_tick` 計時；`FAST=1` 時依行程計算 |

## 2. 硬體

| 原硬體 | 狀態 | 說明 |
|---|---|---|
| Raspberry Pi | ❌ | 換成 FPGA 板（範例：Basys 3） |
| Pi Camera V2（MIPI CSI-2） | ⚠️ | 一般 FPGA 板沒有 MIPI D-PHY，改用 OV7670（DVP）。Kria KV260 等有 MIPI 的板子可以用原相機，但需要 CSI-2 RX IP |
| Parallax 連續旋轉伺服 #900-00008 | ✅ | 3.3 V 訊號可驅動 |
| Waveshare Pan-Tilt HAT（PCA9685） | ✅ | 接 FPGA 的 I2C 直接沿用（HAT 的 5 V 需另外供電），或用 `pan_pwm/tilt_pwm` 直接驅動伺服 |
| PiTFT（ILI9341 + STMPE610） | ⚠️ | 改用 VGA 螢幕 + 板上按鈕 |
| 紙板機構、斜坡、貨箱、補光燈 | ✅ | 完全沿用 |

## 3. 函式逐一對照

| 原函式 | 原行為 | FPGA | 一致性 |
|---|---|---|---|
| `IMAGE_CROP_FIRST_DIM=(265,-35)`, `SECOND_DIM=(290,-250)` | 裁出平台 | `CROP_*` | 換相機要重新校正 |
| `get_freq_dc(pulse)` | `1000/(p+20)` Hz，`p/(p+20)` duty | 週期 20000+p µs，高電位 p µs | 相同 |
| `__init__`：`get_freq_dc(1.5)`、`start(0.0)` | spinner 停止 | `run=0` 時輸出常低 | 相同 |
| `start_spinner` / `stop_spinner` | 1.54 ms / duty 0 | `feeder_servo` | 相同 |
| `setPWMFreq(50)`、`setRotationAngle(1,90)`、`(0,20)` | 初始化 | `pca9685_ctrl`（prescale 121） | 相同 |
| `setRotationAngle`：`Angle*(2000/180)+501` µs → `*4096/20000` | | `angle_lut` | 相同 |
| `get_coin_type`：HoughCircles 取**半徑最大**的圓；`max r >= 20` | 判斷有無硬幣 | 面積等效半徑；30 ≤ r ≤ 50 且通過圓度檢查 | 見 §5-1 |
| `r_f >= 40 → QUARTER`（不看顏色） | | `RQ_QUARTER = 640` | 相同 |
| `get_hist(img[y-r:y+r, x-r:x+r])`：圓形遮罩半徑 r，8×8×8，L2 正規化 | | 遮罩 `(dx²+dy²)·π ≤ A`，bin = B·64+G·8+R，L2 | 相同 |
| `predict(...) != PENNY_TYPE → r_f > 34.5 ? NICKEL : DIME` | 標籤 1 = penny、3 = dime | `RQ_NICKEL = 552` | 相同 |
| `start_job` 第一個迴圈：直到 `type != EMPTY` | 這張不計票 | S_SPIN：任何非 empty（含 unstable）→ 停止 spinner | 相同 |
| `start_job` 第二個迴圈：`counter[t] += 1`（**累計**，不是連續） | EMPTY 累計 3 → 重啟；其他型別累計 3 → 分揀 | S_VOTE，`VOTES=3, EMPTIES=3` | 相同 |
| `put_coin`：penny 0、nickel 60、dime 120、其他 180 | | `pan_of()` | 相同 |
| `dump_coin`：pan → 0.2 s → tilt 120 → 0.5 s → tilt 20 → 0.2 s → pan 90 → `start_spinner` | | `FAST=0` 完全相同；`FAST=1` 見 §4 | — |
| `increment_type_count` → `put_coin` → `update_UI` | 先計數再倒幣 | S_D_PAN 先計數 | 相同 |
| `draw()`：Penny/Nickel/Dime/Quarter 以 topleft (40,10)/(40,30)/(160,10)/(160,30)，`$ %.2f` 大字置中 (160,120)，按鈕置中 (40/160/280, 220) | | `vga_ui` 同座標（×2 輸出 640×480） | 相同 |
| 觸控：`y > 180`，`x ≥ 212` quit、`106 < x < 212` reset、其他 start（只能一次） | | 右/中/左三顆按鈕 | 相同 |
| `reset()` + `update_UI()` | 只清計數，不停機 | 任何狀態都能清除 | 相同 |
| `shutdown()`：`die=True` → `t1.join()` | 執行緒只在偵測迴圈檢查 `die`，所以**手上這枚會先做完** | `quit_req`：S_SPIN 立即停；投票/倒幣中做完這枚才停 | 相同 |
| `shutdown()`：手臂歸位、`exit_PCA9685()`、spinner 停、`GPIO.cleanup()` | | S_HALT，`pca_off` 寫 MODE2 = 0x00 | 相同 |
| `generate_sample_coin_size_img` | 存訓練圖 | `sw_dump` + `collect_dump.py`（直接存硬體特徵） | 功能相同 |
| `load_model_penny_or_dime`（`test_size=.2`） | 訓練 | `train_mlp.py`（`--orig-dirs` 讀原本的資料夾） | 相同演算法 |

## 4. 速度：以手臂為上限（`FAST=1`，預設）

原專題慢在兩個地方：每張照片要 0.3–0.4 s（拍 JPEG、解碼、Hough），倒幣則用固定的 `sleep`。FPGA 版兩處都加速：

| 階段 | 原程式 | FPGA `FAST=1` |
|---|---|---|
| 每次分類 | 一張照片 0.3–0.4 s | **每張影格一筆結果（30 fps = 33 ms）**。直方圖雙緩衝：影格 k 累積的同時，處理器對影格 k−1 做 MLP（約 2 ms） |
| 偵測 + 3 票 | 4 張照片 ≈ 1.4–1.6 s | 約 4–5 張影格 ≈ 0.15 s |
| pan 到位 | 固定 0.2 s | `\|Δ角度\| × MS_PER_DEG + SETTLE_MS`：30° → 90 ms，90° → 210 ms |
| 傾倒 | 固定 0.5 s | `100° × MS_PER_DEG + COIN_SLIDE_MS` = 320 ms |
| 回程 | tilt 上升 0.2 s，**之後**才 pan 回 90 | tilt 上升與 pan 回 90 **同時**（平台已空），spinner 同時重新啟動（原程式也是送出 pan 90 後立即 `start_spinner`） |

**實測結果**（硬幣落到平台到手臂回到原位，不含送幣盤等下一個槽口的時間）：

| | 原專題時序 | FPGA 極速 |
|---|---|---|
| RTL 模擬（`make`，`-DORIG_TIMING`） | ≈2.35 s | 0.80–0.94 s |
| 數位孿生 | 2.21 s | 0.95 s |

加速同時加了一道保護：硬幣剛滑上平台時還在移動，**相鄰影格質心移動超過 `MOVE_TH`（3 px），或上一張還沒有硬幣，就回報 `unstable`**。在 S_SPIN 時它算「偵測到硬幣」（立即停止 spinner），在投票時不計票，所以票數一定來自靜止的硬幣。

手臂速度參數 `MS_PER_DEG = 2`（SG90 約 0.1–0.12 s/60°）是唯一要依實物確認的數字。設得比伺服實際速度快，硬幣會在 pan 還沒到位時被倒出去，數位孿生的「實際伺服速度」滑桿可以重現這個情況。上板後可以逐步調小 `MS_PER_DEG`、`SETTLE_MS`、`COIN_SLIDE_MS`，直到開始失誤再退一格。剩下的瓶頸是送幣盤：轉速（`SPIN_PULSE_US`）提高會增加兩枚同時落下的機率，原作者也提過這點。

## 5. 刻意的差異與原程式的問題

1. **HoughCircles → 面積等效半徑**：平台上一次只有一枚硬幣，兩者量的是同一個半徑。完整 Hough 累加器（x, y, r）需要數 MB 記憶體，不適合 FPGA。差別在兩枚硬幣疊在平台上時：原程式取最大的圓照樣分揀（另一枚會跟著被倒進同一箱），FPGA 版圓度檢查不通過，判為 empty。
2. **`detect_coin_hough_circles`** 是死碼：`circles and ...` 對 numpy 陣列做真值判斷會丟 `ValueError`，原程式也從未呼叫。
3. **`max r >= 20`** 永遠成立，因為 HoughCircles 的 `minRadius=30` 已先過濾。
4. **`event.type is MOUSEBUTTONDOWN`**：以 `is` 比較整數，只是剛好因為 CPython 的小整數快取才正常。
5. **Python 2**（`import thread`、`np.fromstring`、`print` 語句混用），在新版 Raspberry Pi OS 上已無法執行。
6. 還沒按 start 就按 quit：`t1.join()` 對未啟動的執行緒會丟 `RuntimeError`。FPGA 版直接進入 S_HALT。
7. `get_hist` 裡的 `h` 先被當作半高，又被當作直方圖重新賦值。功能正確，但容易誤讀。

## 6. 如果「程式碼」也要一模一樣

純 FPGA 不可能執行原 Python。若要求程式碼幾乎不改，替代方案是 **Zynq SoC（PYNQ-Z2、KV260）**：ARM 端跑 Python 3 + OpenCV + scikit-learn，原程式只需修改：`thread` 改 `threading`、`picamera` 改 USB 或 MIPI 相機、`RPi.GPIO`/`PCA9685.py` 改 PYNQ 的 AXI GPIO/IIC、pygame 改輸出到 HDMI。不過這樣速度會和原版一樣慢。
