# 116 台聯大碩士班電機類 全真猜題模擬考（非官方）

| 檔案 | 內容 |
|---|---|
| `exam.pdf` | 作答卷：電子學（3001）→ 工程數學 C（3005）→ 電磁學（3007），三科各自成卷、各自計時，每科 100 分鐘 |
| `solutions.pdf` | 解析卷：速查答案、逐題解析、歷屆覆蓋表、配題表、押題依據、來源連結 |
| `exam.tex` / `solutions.tex` | 主檔 |
| `common.tex` | 共用前導（字型、CircuiTikZ、版面） |
| `el_exam.tex`, `ema_exam.tex`, `em_exam.tex` | 三科試題 |
| `appendix.tex`, `log_*.tex` | 解析卷附錄與歷屆逐題紀錄表 |

## 編譯

需要 XeLaTeX，以及 `xeCJK`、`circuitikz`、`siunitx`、`enumitem`、`longtable`、`fancyhdr`、`needspace` 等巨集套件（TeX Live 2022 以上的 full 或 medium 加 `collection-langchinese`、`collection-pictures`、`collection-science` 即可）。中文字型預設用 Noto Serif CJK TC；沒有安裝時會自動改用 Noto Sans CJK TC。Windows 上若要換成新細明體或標楷體，修改 `common.tex` 的 `\setCJKmainfont`。

```
xelatex exam.tex
xelatex exam.tex
xelatex solutions.tex
xelatex solutions.tex
```

每個檔案要編譯兩次，頁碼與長表格才會正確。Windows 可用 TeX Live 或 MiKTeX，在命令提示字元中切到本資料夾後執行上面四行。
