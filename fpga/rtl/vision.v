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
// color_mlp: 取代 get_hist() + model_penny_or_dime.predict()
//   hist = cv2.calcHist([img],[0,1,2],mask,[8,8,8],[0,256]*3) ; normalize(L2) ; flatten
//   index = B3*64 + G3*8 + R3  (OpenCV BGR 順序)
//   MLP: 512 -> H (ReLU) -> 1 (logistic) ; 權重由 tools/export_mlp.py 產生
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
    input  wire        arm,                    // 下一張影格開始累積直方圖
    input  wire [9:0]  cx, input wire [9:0] cy, input wire [17:0] area,
    input  wire        dump_en,                // 1 = 每次分類後經 UART 傾印 512 bin 特徵
    input  wire [7:0]  dump_tag,
    input  wire [11:0] dump_rq4,               // 目前硬幣半徑 (1/16 px) -> 傾印供校正
    output reg         done,
    output reg         is_penny,
    output reg signed [47:0] logit,
    output wire        dump_tx);
    // ---- 記憶體 ----
    reg [15:0]        hist [0:511];
    reg signed [7:0]  w1 [0:H*512-1];
    reg signed [31:0] b1 [0:H-1];
    reg signed [15:0] w2 [0:H-1];
    reg signed [47:0] b2 [0:0];
    initial begin
        $readmemh(W1_FILE, w1); $readmemh(B1_FILE, b1);
        $readmemh(W2_FILE, w2); $readmemh(B2_FILE, b2);
    end
    integer k; initial for (k = 0; k < 512; k = k + 1) hist[k] = 0;

    // ---- 遮罩: (dx^2+dy^2)*355 <= area*113  (半徑^2 = area/pi) ----
    reg [9:0] mcx, mcy; reg [17:0] marea;
    wire signed [10:0] dx = $signed({1'b0, x}) - $signed({1'b0, mcx});
    wire signed [10:0] dy = $signed({1'b0, y}) - $signed({1'b0, mcy});
    wire [21:0] d2 = dx*dx + dy*dy;
    wire in_mask = (d2*355) <= (marea*113);
    wire [8:0] bin_idx = {b[4:2], g[5:3], r[4:2]};

    localparam C_IDLE=0, C_ACC=1, C_NORM=2, C_NSQ=3, C_MLP=4, C_DIV=5, C_ACT=6,
               C_FIN=7, C_DUMP=8, C_CLR=9;
    reg [3:0]  st;
    reg [8:0]  hidx; reg [15:0] hrd;
    reg        acc_wr; reg [8:0] acc_idx;
    reg [9:0]  i; reg [7:0] j; reg       pv;       // pipeline valid
    reg [31:0] sumsq; reg [15:0] norm;
    reg signed [31:0] acc;
    reg signed [47:0] outacc;
    reg [31:0] zabs;
    reg        sgn;
    reg signed [7:0]  w1rd;
    // 除法 / 開根
    reg dstart, sstart; reg [31:0] dnum, dden; wire [31:0] dq; wire dbusy, ddone;
    wire [15:0] sroot; wire sbusy, sdone;
    seq_div #(.W(32)) u_div (.clk(clk), .rst(rst), .start(dstart), .num(dnum), .den(dden),
                             .quo(dq), .busy(dbusy), .done(ddone));
    isqrt   #(.W(32)) u_sq  (.clk(clk), .rst(rst), .start(sstart), .x(sumsq), .root(sroot),
                             .busy(sbusy), .done(sdone));
    // UART 傾印
    reg usend; reg [7:0] udata; wire ubusy; reg [10:0] dcnt; reg [2:0] dph;
    uart_tx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) u_tx (.clk(clk), .rst(rst), .send(usend), .data(udata),
                                                  .tx(dump_tx), .busy(ubusy));

    // 單埠 RAM 位址選擇 (同步讀)
    reg [8:0] raddr;
    wire [8:0] rd_a = (st == C_ACC) ? bin_idx : raddr;   // 累積時直接以本像素 bin 讀
    always @(posedge clk) hrd <= hist[rd_a];
    always @(posedge clk) w1rd <= w1[j*512 + i];

    wire signed [31:0] z_signed = sgn ? -$signed(dq) : $signed(dq);
    wire signed [31:0] z_b      = z_signed + b1[j];
    wire signed [31:0] relu     = (z_b[31]) ? 32'sd0 : z_b;

    always @(posedge clk) begin
        done <= 1'b0; dstart <= 1'b0; sstart <= 1'b0; usend <= 1'b0; acc_wr <= 1'b0;
        if (rst) begin st <= C_IDLE; is_penny <= 0; logit <= 0; end
        else case (st)
        C_IDLE: if (arm) begin mcx <= cx; mcy <= cy; marea <= area; st <= C_ACC; end
        // ---- 直方圖: 每個像素 2 個 PCLK, 第 1 拍讀、第 2 拍寫 ----
        C_ACC: begin
            // 第 n 拍: 讀 hist[bin] ; 第 n+1 拍: 寫回 +1 ; 下一像素最早在 n+2 拍 -> 無資料危障
            if (pix_valid && in_mask) begin acc_idx <= bin_idx; acc_wr <= 1'b1; end
            if (acc_wr) hist[acc_idx] <= hrd + 1;
            if (frame_end) begin st <= C_NORM; i <= 0; pv <= 0; sumsq <= 0; raddr <= 0; end
        end
        // ---- L2 範數 ----
        C_NORM: begin
            raddr <= i[8:0] + 1;
            pv <= 1'b1;
            if (pv) sumsq <= sumsq + hrd*hrd;
            if (i == 512) begin st <= C_NSQ; sstart <= 1'b1; end
            else i <= i + 1;
        end
        C_NSQ: if (sdone) begin
            norm <= NORM_L2 ? ((sroot == 0) ? 16'd1 : sroot) : 16'd1;
            j <= 0; i <= 0; pv <= 0; acc <= 0; outacc <= 0; raddr <= 0; st <= C_MLP;
        end
        // ---- 第一層: acc_j = sum_i W1[j][i] * h[i] ----
        C_MLP: begin
            raddr <= i[8:0] + 1;
            pv <= (i < 512);
            if (pv) acc <= acc + w1rd * $signed({1'b0, hrd});
            if (i == 512) begin
                st <= C_DIV;
            end else i <= i + 1;
        end
        C_DIV: begin   // z = (acc << FRAC) / ||h||  (向零截斷)
            sgn  <= acc[31];
            dnum <= (acc[31] ? -acc : acc) << FRAC;
            dden <= {16'd0, norm};
            dstart <= 1'b1; st <= C_ACT;
        end
        C_ACT: if (ddone) begin
            outacc <= outacc + relu * w2[j];
            if (j == H-1) st <= C_FIN;
            else begin j <= j + 1; i <= 0; pv <= 0; acc <= 0; raddr <= 0; st <= C_MLP; end
        end
        C_FIN: begin
            logit    <= outacc + b2[0];
            is_penny <= ($signed(outacc + b2[0]) > 0);
            i <= 0; dcnt <= 0; raddr <= 0; dph <= 0;
            st <= dump_en ? C_DUMP : C_CLR;
        end
        // ---- 特徵傾印: A5 5A tag rq4_hi rq4_lo h0_hi h0_lo ... h511_lo  (1029 bytes) ----
        //      dph: 0 設位址 / 1 等 RAM / 2 送出 / 3 等 UART 忙碌 / 4 等 UART 完成
        C_DUMP: case (dph)
            0: begin raddr <= (dcnt - 5) >> 1; dph <= 1; end
            1: dph <= 2;
            2: begin
                case (dcnt)
                    0: udata <= 8'hA5;
                    1: udata <= 8'h5A;
                    2: udata <= dump_tag;
                    3: udata <= {4'd0, dump_rq4[11:8]};
                    4: udata <= dump_rq4[7:0];
                    default: udata <= dcnt[0] ? hrd[15:8] : hrd[7:0];   // (dcnt-5) 偶數 = 高位元組
                endcase
                usend <= 1'b1; dph <= 3;
            end
            3: if (ubusy) dph <= 4;
            default: if (!ubusy) begin
                dph <= 0;
                if (dcnt == 1028) begin st <= C_CLR; i <= 0; end
                else dcnt <= dcnt + 1;
            end
        endcase
        // ---- 清除直方圖 ----
        C_CLR: begin
            hist[i[8:0]] <= 16'd0;
            if (i == 511) begin st <= C_IDLE; done <= 1'b1; end
            else i <= i + 1;
        end
        default: st <= C_IDLE;
        endcase
    end
endmodule

// --------------------------------------------------------------------
// vision_core: 對應 CoinSorter.get_coin_type()
//   type: 0 = empty, 1 = penny, 2 = nickel, 3 = dime, 4 = quarter
// --------------------------------------------------------------------
module vision_core #(
    parameter CROP_X0 = 160, parameter CROP_X1 = 480,
    parameter CROP_Y0 = 120, parameter CROP_Y1 = 400,
    parameter FG_TH   = 40,
    parameter RQ_MIN  = 30*16, parameter RQ_MAX = 50*16,
    parameter RQ_QUARTER = 40*16,     // r >= 40   -> quarter
    parameter RQ_NICKEL  = 552,       // r >  34.5 -> nickel (非 penny 時)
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

    reg arm; wire cdone, penny; wire signed [47:0] lg;
    color_mlp #(.H(H), .CLK_HZ(PCLK_HZ), .BAUD(BAUD),
                .W1_FILE(W1_FILE), .B1_FILE(B1_FILE), .W2_FILE(W2_FILE), .B2_FILE(B2_FILE)) u_col (
        .clk(pclk), .rst(rst), .pix_valid(pv), .x(x), .y(y), .r(r), .g(g), .b(b), .frame_end(fe),
        .arm(arm), .cx(gcx), .cy(gcy), .area(garea), .dump_en(dump_en), .dump_tag(dump_tag), .dump_rq4(rq_l),
        .done(cdone), .is_penny(penny), .logit(lg), .dump_tx(dump_tx));

    reg st; reg [11:0] rq_l;
    reg g2_seen, g2_pres;   // 直方圖那一張影格本身的幾何結果 (防止硬幣已移走仍被分類)
    always @(posedge pclk) begin
        arm <= 1'b0;
        if (rst) begin st <= 0; res_toggle <= 0; res_type <= 0; res_rq4 <= 0; end
        else if (!st) begin
            if (gdone) begin
                if (!gpres) begin
                    res_type <= 3'd0; res_rq4 <= grq; res_toggle <= ~res_toggle;
                end else if (grq >= RQ_QUARTER && !dump_en) begin
                    res_type <= 3'd4; res_rq4 <= grq; res_toggle <= ~res_toggle;
                end else begin
                    arm <= 1'b1; rq_l <= grq; st <= 1'b1; g2_seen <= 1'b0; g2_pres <= 1'b0;
                end
            end
        end else begin
            if (gdone && !g2_seen) begin g2_seen <= 1'b1; g2_pres <= gpres; end
            if (cdone) begin
            st <= 1'b0; res_rq4 <= rq_l; res_toggle <= ~res_toggle;
            if (!(g2_pres || (gdone && !g2_seen && gpres))) res_type <= 3'd0;   // 硬幣已離開
            else if (rq_l >= RQ_QUARTER) res_type <= 3'd4;
            else if (penny)           res_type <= 3'd1;
            else if (rq_l > RQ_NICKEL) res_type <= 3'd2;
            else                       res_type <= 3'd3;
`ifdef SIM
            $display("[%0t] vision: rq4=%0d (r=%0d.%02d px) cx=%0d cy=%0d area=%0d logit=%0d penny=%0d",
                     $time, rq_l, rq_l/16, (rq_l%16)*100/16, gcx, gcy, garea, lg, penny);
            if (!(g2_pres || (gdone && !g2_seen && gpres)))
                $display("[%0t] vision: coin left platform during histogram frame -> EMPTY", $time);
`endif
            end
        end
    end
endmodule
