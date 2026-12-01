// =====================================================================
// coin_sorter_top.v  -  FPGA 版 "Image Processing Based Coin Sorter"
//   (Cornell ECE5725 Spring 2020, yw482 / zl385) 的完整硬體移植
//
//   原 Raspberry Pi 元件             FPGA 對應
//   -----------------------------    --------------------------------------------
//   Pi Camera V2 (CSI-2)             OV7670 (DVP 8-bit, RGB565) + SCCB 初始化
//   OpenCV + scikit-learn            vision_core (coin_geometry + color_mlp)
//   GPIO13 軟體 PWM -> 連續伺服       feeder_servo -> feeder_pwm
//   Pan-Tilt HAT (PCA9685, I2C)      pca9685_ctrl -> pca_scl/pca_sda (可直接接原 HAT)
//                                    另提供 pan_pwm / tilt_pwm 直接驅動伺服
//   PiTFT + pygame 觸控按鈕          vga_ui (VGA) + btn_start / btn_reset / btn_quit
//   print() 除錯訊息                 uart_tx (每分揀一枚送出 "P/N/D/Q\r\n")
//   threading                        硬體平行, 不需要
// =====================================================================
`timescale 1ns/1ps

module coin_sorter_top #(
    parameter CLK_HZ   = 100_000_000,   // Basys3 = 100 MHz
    parameter PCLK_HZ  = 25_000_000,    // OV7670 PCLK (XCLK=25MHz, CLKRC=0x00 -> PCLK 為 XCLK/2 *... 依設定)
    parameter BAUD     = 115200,
    parameter I2C_HZ   = 100_000,
    // 影像參數 (640x480 相機, 需依實際機構校正, 見 docs)
    parameter CROP_X0  = 160, parameter CROP_X1 = 480,
    parameter CROP_Y0  = 120, parameter CROP_Y1 = 400,
    parameter FG_TH    = 40,
    parameter RQ_MIN   = 30*16, parameter RQ_MAX = 50*16,
    parameter RQ_QUARTER = 40*16, parameter RQ_NICKEL = 552,
    parameter MOVE_TH  = 3,
    parameter H        = 100,
    // 時序: FAST=1 以手臂物理速度為準 (越快越好); FAST=0 + SNAP_MS=350 = 原專題行為
    parameter FAST     = 1, parameter SNAP_MS = 0,
    parameter MS_PER_DEG = 2, parameter SETTLE_MS = 30, parameter COIN_SLIDE_MS = 120,
    parameter T_PAN_MS = 200, parameter T_TILT_MS = 500, parameter T_UP_MS = 200,
    parameter SPIN_PULSE_US = 1540,
    parameter DEBOUNCE_MS = 10,
    parameter W1_FILE = "w1.mem", parameter B1_FILE = "b1.mem",
    parameter W2_FILE = "w2.mem", parameter B2_FILE = "b2.mem",
    parameter FONT_FILE = "font8x16.mem"
)(
    input  wire       clk,
    input  wire       rst_btn,          // 高態有效 (Basys3 中間鍵)
    input  wire       btn_start, input wire btn_reset, input wire btn_quit,
    input  wire       sw_dump,          // 1 = 透過 UART 傾印直方圖特徵 (訓練資料蒐集)
    input  wire [1:0] sw_label,         // 傾印時的標籤: 0 penny 1 nickel 2 dime 3 quarter
    // OV7670
    output reg        cam_xclk,
    input  wire       cam_pclk, input wire cam_vsync, input wire cam_href,
    input  wire [7:0] cam_d,
    output wire       cam_rst_n, output wire cam_pwdn,
    inout  wire       cam_scl, inout wire cam_sda,
    // 致動器
    output wire       feeder_pwm,       // 原 BCM GPIO13
    inout  wire       pca_scl, inout wire pca_sda,   // Waveshare Pan-Tilt HAT
    output wire       pan_pwm, output wire tilt_pwm, // 或直接驅動伺服
    // 顯示 / 除錯
    output wire [3:0] vga_r, output wire [3:0] vga_g, output wire [3:0] vga_b,
    output wire       vga_hs, output wire vga_vs,
    output wire       uart_txd,
    output wire [15:0] led);

    // ---------------- reset ----------------
    reg [3:0] rs; always @(posedge clk) rs <= {rs[2:0], rst_btn};
    wire rst = rs[3];
    reg [2:0] prs; always @(posedge cam_pclk) prs <= {prs[1:0], rst};
    wire prst = prs[2];

    // 相機 XCLK = clk/4 (100 MHz -> 25 MHz)；建議實作時改用 PLL/MMCM
    reg xc; always @(posedge clk) begin xc <= ~xc; if (xc) cam_xclk <= ~cam_xclk; end
    assign cam_rst_n = ~rst;
    assign cam_pwdn  = 1'b0;

    // ---------------- 按鈕 (取代 PiTFT 觸控) ----------------
    wire p_start, p_reset, p_quit;
    btn_debounce #(.CLK_HZ(CLK_HZ), .MS(DEBOUNCE_MS)) d0 (.clk(clk), .rst(rst), .btn_in(btn_start), .pressed(p_start));
    btn_debounce #(.CLK_HZ(CLK_HZ), .MS(DEBOUNCE_MS)) d1 (.clk(clk), .rst(rst), .btn_in(btn_reset), .pressed(p_reset));
    btn_debounce #(.CLK_HZ(CLK_HZ), .MS(DEBOUNCE_MS)) d2 (.clk(clk), .rst(rst), .btn_in(btn_quit),  .pressed(p_quit));

    // ---------------- 相機設定 ----------------
    wire cs_oe, cd_oe, cam_cfg_done;
    assign cam_scl = cs_oe ? 1'b0 : 1'bz;
    assign cam_sda = cd_oe ? 1'b0 : 1'bz;
    ov7670_init #(.CLK_HZ(CLK_HZ)) u_cam_init (.clk(clk), .rst(rst),
        .scl_oe(cs_oe), .sda_oe(cd_oe), .sda_in(cam_sda), .done(cam_cfg_done));

    // ---------------- 視覺 (PCLK 時脈域) ----------------
    reg [1:0] sdump; always @(posedge cam_pclk) sdump <= {sdump[0], sw_dump};
    wire res_tog, dump_tx; wire [2:0] res_type_p; wire [11:0] res_rq4_p;
    vision_core #(.CROP_X0(CROP_X0), .CROP_X1(CROP_X1), .CROP_Y0(CROP_Y0), .CROP_Y1(CROP_Y1),
        .FG_TH(FG_TH), .RQ_MIN(RQ_MIN), .RQ_MAX(RQ_MAX), .RQ_QUARTER(RQ_QUARTER), .RQ_NICKEL(RQ_NICKEL), .MOVE_TH(MOVE_TH),
        .H(H), .PCLK_HZ(PCLK_HZ), .BAUD(BAUD),
        .W1_FILE(W1_FILE), .B1_FILE(B1_FILE), .W2_FILE(W2_FILE), .B2_FILE(B2_FILE)) u_vis (
        .pclk(cam_pclk), .rst(prst), .vsync(cam_vsync), .href(cam_href), .d(cam_d),
        .dump_en(sdump[1]), .dump_tag({6'd0, sw_label}),
        .res_toggle(res_tog), .res_type(res_type_p), .res_rq4(res_rq4_p), .dump_tx(dump_tx));

    // CDC: toggle 同步後再取資料 (資料在下一筆結果前保持穩定)
    wire res_pulse;
    pulse_cdc u_cdc (.dst_clk(clk), .rst(rst), .src_toggle(res_tog), .dst_pulse(res_pulse));
    reg [2:0] res_type; reg [11:0] res_rq4; reg res_valid;
    always @(posedge clk) begin
        res_valid <= res_pulse;
        if (res_pulse) begin res_type <= res_type_p; res_rq4 <= res_rq4_p; end
    end

    // ---------------- 主控制 ----------------
    wire spin; wire [7:0] pan, tilt; wire [15:0] np, nn, nd, nq; wire [19:0] total;
    wire [3:0] state; wire sorted; wire [2:0] stype;
    wire pca_off;
    sorter_ctrl #(.CLK_HZ(CLK_HZ), .FAST(FAST), .SNAP_MS(SNAP_MS), .MS_PER_DEG(MS_PER_DEG),
                  .SETTLE_MS(SETTLE_MS), .COIN_SLIDE_MS(COIN_SLIDE_MS), .T_PAN_MS(T_PAN_MS),
                  .T_TILT_MS(T_TILT_MS), .T_UP_MS(T_UP_MS)) u_ctrl (
        .clk(clk), .rst(rst), .btn_start(p_start), .btn_reset(p_reset), .btn_quit(p_quit),
        .res_valid(res_valid), .res_type(res_type),
        .spinner_run(spin), .pan_angle(pan), .tilt_angle(tilt),
        .n_penny(np), .n_nickel(nn), .n_dime(nd), .n_quarter(nq), .total_cents(total),
        .state(state), .pca_off(pca_off), .sorted_pulse(sorted), .sorted_type(stype));

    // ---------------- 致動器 ----------------
    feeder_servo #(.CLK_HZ(CLK_HZ), .PULSE_US(SPIN_PULSE_US)) u_feed (.clk(clk), .rst(rst), .run(spin), .pwm(feeder_pwm));

    wire ps_oe, pd_oe, pca_ready, pca_nack;
    assign pca_scl = ps_oe ? 1'b0 : 1'bz;
    assign pca_sda = pd_oe ? 1'b0 : 1'bz;
    pca9685_ctrl #(.CLK_HZ(CLK_HZ), .I2C_HZ(I2C_HZ)) u_pca (.clk(clk), .rst(rst),
        .pan_angle(pan), .tilt_angle(tilt), .shutdown(pca_off), .scl_oe(ps_oe), .sda_oe(pd_oe), .sda_in(pca_sda),
        .ready(pca_ready), .nack(pca_nack));

    wire [15:0] pan_us, tilt_us; wire [11:0] o0, o1;
    angle_lut l0 (.angle(pan),  .pulse_us(pan_us),  .pca_off(o0));
    angle_lut l1 (.angle(tilt), .pulse_us(tilt_us), .pca_off(o1));
    servo_pwm #(.CLK_HZ(CLK_HZ)) s_pan  (.clk(clk), .rst(rst), .en(1'b1), .period_us(16'd20000), .pulse_us(pan_us),  .pwm(pan_pwm));
    servo_pwm #(.CLK_HZ(CLK_HZ)) s_tilt (.clk(clk), .rst(rst), .en(1'b1), .period_us(16'd20000), .pulse_us(tilt_us), .pwm(tilt_pwm));

    // ---------------- 顯示 ----------------
    vga_ui #(.CLK_HZ(CLK_HZ), .FONT_FILE(FONT_FILE)) u_vga (.clk(clk), .rst(rst),
        .n_penny(np), .n_nickel(nn), .n_dime(nd), .n_quarter(nq), .total_cents(total), .state(state),
        .vga_r(vga_r), .vga_g(vga_g), .vga_b(vga_b), .hsync(vga_hs), .vsync(vga_vs));

    // ---------------- UART log (取代 print) ----------------
    reg [1:0] lph; reg lsend; reg [7:0] ldata; wire lbusy, log_tx; reg [2:0] ltype;
    uart_tx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) u_log (.clk(clk), .rst(rst), .send(lsend), .data(ldata), .tx(log_tx), .busy(lbusy));
    reg lwait;
    always @(posedge clk) begin
        lsend <= 1'b0;
        if (rst) begin lph <= 0; lwait <= 0; end
        else if (sorted && lph == 0 && !lwait) begin ltype <= stype; lph <= 1; end
        else if (lph != 0 && !lbusy && !lsend && !lwait) begin
            case (lph)
                1: ldata <= (ltype==1) ? "P" : (ltype==2) ? "N" : (ltype==3) ? "D" : "Q";
                2: ldata <= 8'h0D;
                default: ldata <= 8'h0A;
            endcase
            lsend <= 1'b1; lwait <= 1'b1;
            lph <= (lph == 3) ? 2'd0 : lph + 1;
        end else if (lwait && lbusy) lwait <= 1'b0;
    end
    reg [1:0] sd2; always @(posedge clk) sd2 <= {sd2[0], sw_dump};
    assign uart_txd = sd2[1] ? dump_tx : log_tx;

    assign led = {state, spin, pca_ready, pca_nack, cam_cfg_done, 1'b0, res_type, res_rq4[11:8]};
endmodule
