// =====================================================================
// vision.v  -  取代原 Python 的 take_snapshot + OpenCV + scikit-learn
//
//   原程式 (Raspberry Pi)                        FPGA 對應
//   ------------------------------------------   ------------------------------
//   picamera.capture(JPEG q=100)                 dvp_capture   (OV7670 RGB565 串流)
//   img[265:-35, 290:-250]  (裁切平台區域)        CROP_X0/X1/Y0/Y1 參數
//   cv2.cvtColor(BGR2GRAY)                       同係數 (4899,9617,1868)>>14
//   cv2.HoughCircles(minR=30,maxR=50) 取最大圓    coin_geometry: 前景分割 + 面積等效半徑
//                                                 + 圓度檢查 (bbox 比) -> r (1/16 px)
//   r>=40 -> quarter                              RQ_QUARTER = 40*16
//   get_hist: 圓形遮罩, calcHist 8x8x8, normalize  color_mlp: 512 bin BRAM 直方圖, L2 正規化
//   MLPClassifier(lbfgs).predict  (penny?)        color_mlp: 定點數 MLP 推論 (權重 .mem)
//   r>34.5 -> nickel 否則 dime                    RQ_NICKEL = 34.5*16 = 552
//
// 全部在相機 PCLK 時脈域執行 (OV7670 PCLK 需持續輸出)；結果以 toggle 送至系統時脈域
// =====================================================================
`timescale 1ns/1ps

module dvp_capture(
    input  wire       pclk, input wire rst,
    input  wire       vsync, input wire href, input wire [7:0] d,
    output reg        pix_valid,
    output reg [9:0]  x, output reg [9:0] y,
    output reg [4:0]  r, output reg [5:0] g, output reg [4:0] b,
    output reg        frame_end);       // VSYNC 上升 = 一張影格結束
    reg ph; reg [7:0] first; reg href_d, vsync_d; reg [9:0] xc, yc;
    always @(posedge pclk) begin
        pix_valid <= 1'b0; frame_end <= 1'b0;
        href_d <= href; vsync_d <= vsync;
        if (rst) begin ph <= 0; xc <= 0; yc <= 0; end
        else begin
            if (vsync && !vsync_d) frame_end <= 1'b1;
            if (vsync) begin xc <= 0; yc <= 0; ph <= 0; end
            else if (href) begin
                if (!ph) begin first <= d; ph <= 1'b1; end
                else begin
                    ph <= 1'b0;
                    r <= first[7:3]; g <= {first[2:0], d[7:5]}; b <= d[4:0];
                    x <= xc; y <= yc; pix_valid <= 1'b1; xc <= xc + 1;
                end
            end else begin
                ph <= 1'b0; xc <= 0;
                if (href_d) yc <= yc + 1;
            end
        end
    end
endmodule

// --------------------------------------------------------------------
module coin_geometry #(
    parameter CROP_X0 = 290, parameter CROP_X1 = 774,   // 依實際相機重新校正
    parameter CROP_Y0 = 265, parameter CROP_Y1 = 733,
    parameter FG_TH   = 40,                             // |gray - 背景| 門檻
    parameter CIRC_LO = 66, parameter CIRC_HI = 92,     // area/(w*h) 百分比 (圓 = 78.5)
    parameter RQ_MIN  = 30*16, parameter RQ_MAX = 50*16 // HoughCircles minRadius/maxRadius
)(
    input  wire       clk, input wire rst,
    input  wire       pix_valid, input wire [9:0] x, input wire [9:0] y,
    input  wire [4:0] r, input wire [5:0] g, input wire [4:0] b,
    input  wire       frame_end,
    output reg        done,
    output reg        present,
    output reg [11:0] rq4,          // 等效半徑, 單位 1/16 pixel
    output reg [9:0]  cx, output reg [9:0] cy,
    output reg [17:0] area,
    output reg [7:0]  bg_level);
    // 背景亮度 = 裁切區外圍 BORDER 像素寬的環帶平均 (硬幣不會出現在邊緣)
    localparam integer BORDER = 8;
    localparam integer CROP_N = (CROP_X1-CROP_X0)*(CROP_Y1-CROP_Y0)
                              - (CROP_X1-CROP_X0-2*BORDER)*(CROP_Y1-CROP_Y0-2*BORDER);
    localparam [31:0] RECIP  = 64'h1_0000_0000 / CROP_N;
    localparam integer A_CAP = (RQ_MAX*RQ_MAX*355)/(113*256) * 2;   // 2 倍最大圓面積

    // ---- 灰階 (OpenCV 定點係數) ----
    wire [7:0] r8 = {r, r[4:2]}, g8 = {g, g[5:4]}, b8 = {b, b[4:2]};
    wire [23:0] gw = r8*4899 + g8*9617 + b8*1868 + 8192;
    wire [7:0] gray = gw[21:14];
    wire in_crop = (x >= CROP_X0) && (x < CROP_X1) && (y >= CROP_Y0) && (y < CROP_Y1);
    wire in_ring = in_crop && ((x < CROP_X0+BORDER) || (x >= CROP_X1-BORDER) ||
                               (y < CROP_Y0+BORDER) || (y >= CROP_Y1-BORDER));
    wire [8:0] diff = (gray > bg_level) ? gray - bg_level : bg_level - gray;
    wire fg_raw = in_crop && (diff > FG_TH);

    // ---- 水平 3 點多數決濾波 (去除孤立雜點) ----
    reg f1, f2; reg [9:0] x1, y1; reg in1;
    wire maj = (f2 & f1) | (f1 & fg_raw) | (f2 & fg_raw);  // 評估的是 x1 這點
    reg [17:0] a_acc; reg [27:0] sx_acc, sy_acc; reg [31:0] gsum;
    reg [9:0]  xmn, xmx, ymn, ymx;
    reg [17:0] a_l;  reg [27:0] sx_l, sy_l; reg [9:0] xmn_l, xmx_l, ymn_l, ymx_l;

    // ---- 每張影格結束後的循序計算 ----
    reg [3:0] st; reg dstart, sstart; reg [31:0] dnum, dden; wire [31:0] dq; wire dbusy, ddone;
    wire [15:0] sroot; wire sbusy, sdone;
    seq_div #(.W(32)) u_div (.clk(clk), .rst(rst), .start(dstart), .num(dnum), .den(dden),
                             .quo(dq), .busy(dbusy), .done(ddone));
    isqrt   #(.W(32)) u_sq  (.clk(clk), .rst(rst), .start(sstart), .x(dq), .root(sroot),
                             .busy(sbusy), .done(sdone));
    wire [9:0]  w = xmx_l - xmn_l + 1, h = ymx_l - ymn_l + 1;
    wire [19:0] wh = w*h;
    wire [26:0] a100 = a_l*100;
    wire circ_ok = (a_l != 0) && (a100 >= CIRC_LO*wh) && (a100 <= CIRC_HI*wh) &&
                   (((w > h) ? (w-h) : (h-w))*4 <= ((w > h) ? w : h));

    always @(posedge clk) begin
        done <= 1'b0; dstart <= 1'b0; sstart <= 1'b0;
        if (rst) begin
            f1 <= 0; f2 <= 0; a_acc <= 0; sx_acc <= 0; sy_acc <= 0; gsum <= 0;
            xmn <= 10'h3FF; ymn <= 10'h3FF; xmx <= 0; ymx <= 0; st <= 0; bg_level <= 8'd0;
            present <= 0; rq4 <= 0; cx <= 0; cy <= 0; area <= 0;
        end else begin
            if (pix_valid) begin
                f2 <= f1; f1 <= fg_raw; x1 <= x; y1 <= y; in1 <= in_crop;
                if (in_ring) gsum <= gsum + gray;
                if (in1 && maj) begin
                    a_acc <= a_acc + 1; sx_acc <= sx_acc + x1; sy_acc <= sy_acc + y1;
                    if (x1 < xmn) xmn <= x1;  if (x1 > xmx) xmx <= x1;
                    if (y1 < ymn) ymn <= y1;  if (y1 > ymx) ymx <= y1;
                end
            end
            if (frame_end) begin
                a_l <= a_acc; sx_l <= sx_acc; sy_l <= sy_acc;
                xmn_l <= xmn; xmx_l <= xmx; ymn_l <= ymn; ymx_l <= ymx;
                bg_level <= (gsum * {32'd0, RECIP}) >> 32;   // 下一張影格的背景亮度
                a_acc <= 0; sx_acc <= 0; sy_acc <= 0; gsum <= 0; f1 <= 0; f2 <= 0;
                xmn <= 10'h3FF; ymn <= 10'h3FF; xmx <= 0; ymx <= 0;
                st <= 1;
            end else case (st)
                1: if (a_l == 0 || a_l > A_CAP) begin   // 無前景或遠大於硬幣 (例如光線變化)
                       present <= 0; rq4 <= (a_l == 0) ? 12'd0 : 12'hFFF; area <= a_l; done <= 1; st <= 0;
                   end else begin dnum <= sx_l; dden <= a_l; dstart <= 1; st <= 2; end
                2: if (ddone) begin cx <= dq[9:0]; dnum <= sy_l; dden <= a_l; dstart <= 1; st <= 3; end
                3: if (ddone) begin cy <= dq[9:0]; dnum <= a_l*28928; dden <= 355; dstart <= 1; st <= 4; end
                   // r = sqrt(area/pi) ; rq4 = sqrt(area*256*113/355)
                4: if (ddone) begin sstart <= 1; st <= 5; end
                5: if (sdone) begin
                       rq4 <= (sroot > 16'hFFF) ? 12'hFFF : sroot[11:0];
                       area <= a_l;
                       present <= circ_ok && (sroot >= RQ_MIN) && (sroot <= RQ_MAX);
                       done <= 1; st <= 0;
                   end
                default: st <= 0;
            endcase
        end
    end
endmodule

// --------------------------------------------------------------------
// tdp_ram: 真雙埠 RAM (直方圖 ping-pong 兩個 512-bin 緩衝 = 1024 x 16)
// --------------------------------------------------------------------
module tdp_ram #(parameter AW = 10, parameter DW = 16)(
    input  wire          clk,
    input  wire [AW-1:0] addr_a, input wire we_a, input wire [DW-1:0] din_a, output reg [DW-1:0] dout_a,
    input  wire [AW-1:0] addr_b, input wire we_b, input wire [DW-1:0] din_b, output reg [DW-1:0] dout_b);
    reg [DW-1:0] mem [0:(1<<AW)-1];
    integer k; initial for (k = 0; k < (1<<AW); k = k + 1) mem[k] = 0;
    always @(posedge clk) begin if (we_a) mem[addr_a] <= din_a; dout_a <= mem[addr_a]; end
    always @(posedge clk) begin if (we_b) mem[addr_b] <= din_b; dout_b <= mem[addr_b]; end
endmodule

// --------------------------------------------------------------------
// color_mlp: 取代 get_hist() + model_penny_or_dime.predict()
//   原程式: crop = img[y-r:y+r, x-r:x+r] ; 圓形遮罩半徑 r ;
//           cv2.calcHist([crop],[0,1,2],m,[8,8,8],[0,256]*3) ; cv2.normalize (L2) ; flatten
//   index = B3*64 + G3*8 + R3  (OpenCV BGR 順序)
//   MLP: 512 -> H (ReLU) -> 1 (logistic) ; 權重由 tools/train_mlp.py 產生
//
//   加速設計 (每張影格都出一筆結果):
//     * 兩個直方圖緩衝 ping-pong: 影格 k 累積到緩衝 A 的同時, 處理器對緩衝 B
//       (影格 k-1) 做 L2 + MLP + 清除 (約 55k 週期 << 一張影格)
//     * 遮罩用上一張影格的幾何結果 (mask_ld), 硬幣是否移動由 vision_core 檢查
// --------------------------------------------------------------------
module color_mlp #(
    parameter H       = 100,          // sklearn 預設 hidden_layer_sizes=(100,)
    parameter FRAC    = 8,            // 隱藏層定點小數位
    parameter NORM_L2 = 1,            // 1 = cv2.normalize 預設 L2
    parameter CLK_HZ  = 25_000_000,   // PCLK (傾印 UART 用)
    parameter BAUD    = 115200,
    parameter W1_FILE = "w1.mem", parameter B1_FILE = "b1.mem",
    parameter W2_FILE = "w2.mem", parameter B2_FILE = "b2.mem"
)(
    input  wire        clk, input wire rst,
    input  wire        pix_valid, input wire [9:0] x, input wire [9:0] y,
    input  wire [4:0]  r, input wire [5:0] g, input wire [4:0] b,
    input  wire        frame_end,
    input  wire        mask_ld,                // 載入下一張影格的遮罩 (上一張的幾何)
    input  wire [9:0]  cx, input wire [9:0] cy, input wire [17:0] area,
    input  wire        dump_en,                // 1 = 每次分類後經 UART 傾印 512 bin 特徵
    input  wire [7:0]  dump_tag,
    input  wire [11:0] dump_rq4,               // 正在處理的緩衝之半徑 (校正用)
    input  wire        dump_ok,                // 正在處理的緩衝: 有硬幣且靜止才傾印
    output wire        proc_buf,
    output reg         filled,                 // 一張影格的直方圖累積完成 (frame_end 時)
    output reg         filled_buf,
    output reg         done,                   // 某緩衝處理完成
    output reg         done_buf,
    output reg         is_penny,
    output reg signed [47:0] logit,
    output wire        dump_tx);
    // ---- 權重 ----
    reg signed [7:0]  w1 [0:H*512-1];
    reg signed [31:0] b1 [0:H-1];
    reg signed [15:0] w2 [0:H-1];
    reg signed [47:0] b2 [0:0];
    initial begin
        $readmemh(W1_FILE, w1); $readmemh(B1_FILE, b1);
        $readmemh(W2_FILE, w2); $readmemh(B2_FILE, b2);
    end

    // ---- 遮罩: (dx^2+dy^2)*355 <= area*113  (半徑^2 = area/pi) ----
    reg [9:0] mcx, mcy; reg [17:0] marea;
    wire signed [10:0] dx = $signed({1'b0, x}) - $signed({1'b0, mcx});
    wire signed [10:0] dy = $signed({1'b0, y}) - $signed({1'b0, mcy});
    wire [21:0] d2 = dx*dx + dy*dy;
    wire in_mask = (d2*355) <= (marea*113);
    wire [8:0] bin_idx = {b[4:2], g[5:3], r[4:2]};

    // ---- 直方圖 RAM: A 埠 = 累積 (讀-改-寫), B 埠 = 處理器 ----
    reg  [1:0] clean, full;
    reg        abuf, acc_on, pbuf;
    assign proc_buf = pbuf;
    reg        acc_wr; reg [9:0] acc_addr;
    wire [15:0] douta, doutb;
    wire [9:0] addr_a = acc_wr ? acc_addr : {abuf, bin_idx};
    reg  [8:0] raddr; reg web; reg [8:0] waddr;
    wire [9:0] addr_b = web ? {pbuf, waddr} : {pbuf, raddr};
    tdp_ram #(.AW(10), .DW(16)) u_hist (.clk(clk),
        .addr_a(addr_a), .we_a(acc_wr), .din_a(douta + 16'd1), .dout_a(douta),
        .addr_b(addr_b), .we_b(web), .din_b(16'd0), .dout_b(doutb));

    localparam C_IDLE=0, C_NORM=2, C_NSQ=3, C_MLP=4, C_DIV=5, C_ACT=6, C_FIN=7, C_DUMP=8, C_CLR=9;
    reg [3:0]  st;
    reg [9:0]  i; reg [7:0] j; reg pv;
    reg [31:0] sumsq; reg [15:0] norm;
    reg signed [31:0] acc;
    reg signed [47:0] outacc;
    reg        sgn;
    reg signed [7:0]  w1rd;
    always @(posedge clk) w1rd <= w1[j*512 + i];
    reg dstart, sstart; reg [31:0] dnum, dden; wire [31:0] dq; wire dbusy, ddone;
    wire [15:0] sroot; wire sbusy, sdone;
    seq_div #(.W(32)) u_div (.clk(clk), .rst(rst), .start(dstart), .num(dnum), .den(dden),
                             .quo(dq), .busy(dbusy), .done(ddone));
    isqrt   #(.W(32)) u_sq  (.clk(clk), .rst(rst), .start(sstart), .x(sumsq), .root(sroot),
                             .busy(sbusy), .done(sdone));
    reg usend; reg [7:0] udata; wire ubusy; reg [10:0] dcnt; reg [2:0] dph;
    uart_tx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) u_tx (.clk(clk), .rst(rst), .send(usend), .data(udata),
                                                  .tx(dump_tx), .busy(ubusy));
    reg [7:0] tag_l; reg [11:0] rq_l;

    wire signed [31:0] z_signed = sgn ? -$signed(dq) : $signed(dq);
    wire signed [31:0] z_b      = z_signed + b1[j];
    wire signed [31:0] relu     = (z_b[31]) ? 32'sd0 : z_b;

    always @(posedge clk) begin
        done <= 1'b0; filled <= 1'b0; dstart <= 1'b0; sstart <= 1'b0; usend <= 1'b0; acc_wr <= 1'b0; web <= 1'b0;
        if (rst) begin
            st <= C_IDLE; is_penny <= 0; logit <= 0; clean <= 2'b11; full <= 2'b00;
            acc_on <= 1'b0; abuf <= 1'b0; mcx <= 0; mcy <= 0; marea <= 0;
        end else begin
            if (mask_ld) begin mcx <= cx; mcy <= cy; marea <= area; end
            // ---- 累積: 第 n 拍讀 / 第 n+1 拍寫 (像素至少間隔 2 拍) ----
            if (acc_on && pix_valid && in_mask) begin acc_addr <= {abuf, bin_idx}; acc_wr <= 1'b1; end

            // ---- 處理器 (B 埠) ----
            case (st)
            C_IDLE: if (full != 2'b00) begin
                pbuf <= (full == 2'b11) ? ~filled_buf : full[1];    // 兩個都滿時先處理較舊的
                full[(full == 2'b11) ? ~filled_buf : full[1]] <= 1'b0;
                st <= C_NORM; i <= 0; pv <= 0; sumsq <= 0; raddr <= 0;
            end
            C_NORM: begin
                raddr <= i[8:0] + 1; pv <= 1'b1;
                if (pv) sumsq <= sumsq + doutb*doutb;
                if (i == 512) begin st <= C_NSQ; sstart <= 1'b1; end else i <= i + 1;
            end
            C_NSQ: if (sdone) begin
                norm <= NORM_L2 ? ((sroot == 0) ? 16'd1 : sroot) : 16'd1;
                j <= 0; i <= 0; pv <= 0; acc <= 0; outacc <= 0; raddr <= 0; st <= C_MLP;
            end
            C_MLP: begin
                raddr <= i[8:0] + 1; pv <= (i < 512);
                if (pv) acc <= acc + w1rd * $signed({1'b0, doutb});
                if (i == 512) st <= C_DIV; else i <= i + 1;
            end
            C_DIV: begin
                sgn <= acc[31]; dnum <= (acc[31] ? -acc : acc) << FRAC; dden <= {16'd0, norm};
                dstart <= 1'b1; st <= C_ACT;
            end
            C_ACT: if (ddone) begin
                outacc <= outacc + relu * w2[j];
                if (j == H-1) st <= C_FIN;
                else begin j <= j + 1; i <= 0; pv <= 0; acc <= 0; raddr <= 0; st <= C_MLP; end
            end
            C_FIN: begin
                logit <= outacc + b2[0]; is_penny <= ($signed(outacc + b2[0]) > 0);
                i <= 0; dcnt <= 0; raddr <= 0; dph <= 0;
                tag_l <= dump_tag; rq_l <= dump_rq4;
                st <= (dump_en && dump_ok) ? C_DUMP : C_CLR;
            end
            // 特徵傾印: A5 5A tag rq4_hi rq4_lo h0_hi h0_lo ... h511_lo  (1029 bytes)
            C_DUMP: case (dph)
                0: begin raddr <= (dcnt - 5) >> 1; dph <= 1; end
                1: dph <= 2;
                2: begin
                    case (dcnt)
                        0: udata <= 8'hA5;
                        1: udata <= 8'h5A;
                        2: udata <= tag_l;
                        3: udata <= {4'd0, rq_l[11:8]};
                        4: udata <= rq_l[7:0];
                        default: udata <= dcnt[0] ? doutb[15:8] : doutb[7:0];   // (dcnt-5) 偶數 = 高位元組
                    endcase
                    usend <= 1'b1; dph <= 3;
                end
                3: if (ubusy) dph <= 4;
                default: if (!ubusy) begin
                    dph <= 0;
                    if (dcnt == 1028) begin st <= C_CLR; i <= 0; end else dcnt <= dcnt + 1;
                end
            endcase
            C_CLR: begin
                web <= 1'b1; waddr <= i[8:0];
                if (i == 512) begin
                    web <= 1'b0; clean[pbuf] <= 1'b1; done <= 1'b1; done_buf <= pbuf; st <= C_IDLE;
                end else i <= i + 1;
            end
            default: st <= C_IDLE;
            endcase

            // ---- 影格邊界: 交出已滿的緩衝, 選下一個乾淨緩衝 ----
            if (frame_end) begin
                if (acc_on) begin full[abuf] <= 1'b1; filled <= 1'b1; filled_buf <= abuf; end
                if (clean[~abuf])     begin abuf <= ~abuf; acc_on <= 1'b1; clean[~abuf] <= 1'b0; end
                else if (clean[abuf]) begin                 acc_on <= 1'b1; clean[abuf]  <= 1'b0; end
                else acc_on <= 1'b0;      // 兩個緩衝都在忙 (僅傾印模式), 略過此影格
            end
        end
    end
endmodule

// --------------------------------------------------------------------
// vision_core: 對應 CoinSorter.get_coin_type()，每張影格輸出一筆結果
//   type: 0 = empty, 1 = penny, 2 = nickel, 3 = dime, 4 = quarter,
//         5 = unstable (硬幣仍在滑動: 上一張沒有硬幣或質心移動 > MOVE_TH)
//         -> 等同原程式「偵測到非 empty」但不計票
// --------------------------------------------------------------------
module vision_core #(
    parameter CROP_X0 = 160, parameter CROP_X1 = 480,
    parameter CROP_Y0 = 120, parameter CROP_Y1 = 400,
    parameter FG_TH   = 40,
    parameter RQ_MIN  = 30*16, parameter RQ_MAX = 50*16,
    parameter RQ_QUARTER = 40*16,     // r >= 40   -> quarter
    parameter RQ_NICKEL  = 552,       // r >  34.5 -> nickel (非 penny 時)
    parameter MOVE_TH = 3,            // 相鄰影格質心移動門檻 (px)
    parameter H = 100, parameter PCLK_HZ = 25_000_000, parameter BAUD = 115200,
    parameter W1_FILE = "w1.mem", parameter B1_FILE = "b1.mem",
    parameter W2_FILE = "w2.mem", parameter B2_FILE = "b2.mem"
)(
    input  wire       pclk, input wire rst,
    input  wire       vsync, input wire href, input wire [7:0] d,
    input  wire       dump_en, input wire [7:0] dump_tag,
    output reg        res_toggle,      // 每產生一筆結果翻轉一次
    output reg [2:0]  res_type,
    output reg [11:0] res_rq4,
    output wire       dump_tx);
    wire pv, fe; wire [9:0] x, y; wire [4:0] r, b; wire [5:0] g;
    dvp_capture u_cap (.pclk(pclk), .rst(rst), .vsync(vsync), .href(href), .d(d),
        .pix_valid(pv), .x(x), .y(y), .r(r), .g(g), .b(b), .frame_end(fe));

    wire gdone, gpres; wire [11:0] grq; wire [9:0] gcx, gcy; wire [17:0] garea; wire [7:0] bgl;
    coin_geometry #(.CROP_X0(CROP_X0), .CROP_X1(CROP_X1), .CROP_Y0(CROP_Y0), .CROP_Y1(CROP_Y1),
                    .FG_TH(FG_TH), .RQ_MIN(RQ_MIN), .RQ_MAX(RQ_MAX)) u_geo (
        .clk(pclk), .rst(rst), .pix_valid(pv), .x(x), .y(y), .r(r), .g(g), .b(b), .frame_end(fe),
        .done(gdone), .present(gpres), .rq4(grq), .cx(gcx), .cy(gcy), .area(garea), .bg_level(bgl));

    // 每個直方圖緩衝的標籤: 該影格自己的幾何結果
    reg [1:0] t_pres, t_stab; reg [11:0] t_rq0, t_rq1; reg [17:0] t_ar0, t_ar1;
    reg       pend; reg pend_buf;          // 最近填滿、等待幾何標籤的緩衝
    reg       p_pres; reg [9:0] p_cx, p_cy; // 上一張影格的幾何
    wire cfilled, cfbuf, cdone, cdbuf, penny, ppb; wire signed [47:0] lg;
    color_mlp #(.H(H), .CLK_HZ(PCLK_HZ), .BAUD(BAUD),
                .W1_FILE(W1_FILE), .B1_FILE(B1_FILE), .W2_FILE(W2_FILE), .B2_FILE(B2_FILE)) u_col (
        .clk(pclk), .rst(rst), .pix_valid(pv), .x(x), .y(y), .r(r), .g(g), .b(b), .frame_end(fe),
        .mask_ld(gdone), .cx(gcx), .cy(gcy), .area(garea),
        .dump_en(dump_en), .dump_tag(dump_tag), .dump_rq4(ppb ? t_rq1 : t_rq0),
        .dump_ok(t_pres[ppb] && t_stab[ppb]), .proc_buf(ppb),
        .filled(cfilled), .filled_buf(cfbuf), .done(cdone), .done_buf(cdbuf),
        .is_penny(penny), .logit(lg), .dump_tx(dump_tx));

    wire [9:0] mvx = (gcx > p_cx) ? gcx - p_cx : p_cx - gcx;
    wire [9:0] mvy = (gcy > p_cy) ? gcy - p_cy : p_cy - gcy;
    wire stable = p_pres && (mvx <= MOVE_TH) && (mvy <= MOVE_TH);
    wire       dpres = t_pres[cdbuf], dstab = t_stab[cdbuf];
    wire [11:0] drq  = cdbuf ? t_rq1 : t_rq0;

    always @(posedge pclk) begin
        if (rst) begin res_toggle <= 0; res_type <= 0; res_rq4 <= 0; pend <= 0; p_pres <= 0; t_pres <= 0; t_stab <= 0; end
        else begin
            if (cfilled) begin pend <= 1'b1; pend_buf <= cfbuf; end
            if (gdone) begin
                if (pend || cfilled) begin       // 這張影格有累積直方圖 -> 記下標籤
                    t_pres[cfilled ? cfbuf : pend_buf] <= gpres;
                    t_stab[cfilled ? cfbuf : pend_buf] <= stable;
                    if (cfilled ? cfbuf : pend_buf) begin t_rq1 <= grq; t_ar1 <= garea; end
                    else begin t_rq0 <= grq; t_ar0 <= garea; end
                    pend <= 1'b0;
                end
                p_pres <= gpres; p_cx <= gcx; p_cy <= gcy;
            end
            if (cdone) begin
                res_rq4 <= drq; res_toggle <= ~res_toggle;
                if (!dpres)                 res_type <= 3'd0;
                else if (!dstab)            res_type <= 3'd5;
                else if (drq >= RQ_QUARTER) res_type <= 3'd4;    // r >= 40 不看顏色
                else if (penny)             res_type <= 3'd1;
                else if (drq > RQ_NICKEL)   res_type <= 3'd2;
                else                        res_type <= 3'd3;
`ifdef SIM
                if (dpres && dstab)
                    $display("[%0t] vision: rq4=%0d (r=%0d.%02d px) area=%0d logit=%0d penny=%0d",
                             $time, drq, drq/16, (drq%16)*100/16, cdbuf ? t_ar1 : t_ar0, lg, penny);
`endif
            end
        end
    end
endmodule
