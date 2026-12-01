# FPGA 影像辨識硬幣分揀機

把 Cornell ECE5725 專題 "Image Processing Based Coin Sorter" 從 Raspberry Pi + Python 移植到 FPGA（純 Verilog）。

- `fpga/` — RTL、testbench、訓練/匯出工具、Basys 3 腳位（說明見 `fpga/README.md`）
- `docs/COMPATIBILITY.md` — 原程式相容性排查報告
- `docs/digital_twin.html` — 數位孿生網站（瀏覽器直接開啟；原始碼 `docs/twin/src.html`，用 `docs/twin/build.sh` 重建）
