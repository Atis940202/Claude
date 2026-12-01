// =====================================================================
// i2c.v
//   i2c_wr8      : 單一暫存器寫入 (START, ADDR+W, REG, DATA, STOP)
//                  開汲極輸出: *_oe=1 時拉低; 外部需上拉電阻
//   pca9685_ctrl : 取代 Waveshare Pan-Tilt HAT 的 Python 驅動 (PCA9685.py)
//                  初始化序列與 setPWMFreq(50) 完全相同，
//                  之後當 pan/tilt 角度改變時寫入 LEDn_ON/OFF 暫存器
//                  原程式: channel 1 = pan, channel 0 = tilt, 位址 0x40
//   ov7670_init  : 以 SCCB 設定 OV7670 為 VGA RGB565 (FPGA 版相機)
// =====================================================================
`timescale 1ns/1ps

module i2c_wr8 #(parameter CLK_HZ = 100_000_000, parameter I2C_HZ = 100_000)(
    input  wire       clk, input wire rst,
    input  wire       start,
    input  wire [6:0] dev,
    input  wire [7:0] reg_a,
    input  wire [7:0] data,
    output reg        busy,
    output reg        nack,       // 任何一個 ACK 位元為 1 時置位
    output reg        scl_oe,
    output reg        sda_oe,
    input  wire       sda_in);
    localparam integer Q = (CLK_HZ/I2C_HZ/4 < 1) ? 1 : CLK_HZ/I2C_HZ/4;  // 四分之一 bit 時間
    reg [31:0] c; reg [1:0] ph; reg [5:0] st; reg [26:0] sh; reg [4:0] bitn;
    // sh: {dev,0,ack, reg,ack, data,ack} = 27 bits
    localparam S_IDLE=0, S_START=1, S_BITS=2, S_STOP=3;
    always @(posedge clk) begin
        if (rst) begin busy <= 0; scl_oe <= 0; sda_oe <= 0; st <= S_IDLE; nack <= 0; c <= 0; ph <= 0; end
        else case (st)
        S_IDLE: begin
            scl_oe <= 0; sda_oe <= 0;
            if (start) begin
                busy <= 1; nack <= 0; st <= S_START; c <= 0; ph <= 0;
                sh <= {dev, 1'b0, 1'b1, reg_a, 1'b1, data, 1'b1};
                bitn <= 0;
            end
        end
        S_START: if (c == Q-1) begin c <= 0; ph <= ph + 1;
                case (ph)
                    0: sda_oe <= 1;          // SDA 下降 (SCL 高) = START
                    1: scl_oe <= 1;
                    3: st <= S_BITS;
                    default: ;
                endcase
            end else c <= c + 1;
        S_BITS: if (c == Q-1) begin c <= 0; ph <= ph + 1;
                case (ph)
                    0: sda_oe <= ~sh[26];    // SCL 低時改變資料 (ACK 位元 sh=1 -> 釋放)
                    1: scl_oe <= 0;          // SCL 上升
                    2: if ((bitn==8 || bitn==17 || bitn==26) && sda_in) nack <= 1;
                    3: begin
                        scl_oe <= 1; sh <= {sh[25:0], 1'b1}; bitn <= bitn + 1;
                        if (bitn == 26) st <= S_STOP;
                    end
                endcase
            end else c <= c + 1;
        S_STOP: if (c == Q-1) begin c <= 0; ph <= ph + 1;
                case (ph)
                    0: sda_oe <= 1;
                    1: scl_oe <= 0;
                    2: sda_oe <= 0;          // SDA 上升 (SCL 高) = STOP
                    3: begin st <= S_IDLE; busy <= 0; end
                endcase
            end else c <= c + 1;
        default: st <= S_IDLE;
        endcase
    end
endmodule

module pca9685_ctrl #(
    parameter CLK_HZ = 100_000_000,
    parameter I2C_HZ = 100_000,
    parameter [6:0] ADDR = 7'h40,
    parameter PAN_CH = 1,
    parameter TILT_CH = 0
)(
    input  wire       clk, input wire rst,
    input  wire [7:0] pan_angle,
    input  wire [7:0] tilt_angle,
    input  wire       shutdown,    // exit_PCA9685(): MODE2 <= 0x00 (Waveshare 驅動)
    output wire       scl_oe, output wire sda_oe, input wire sda_in,
    output reg        ready,
    output wire       nack);
    // Waveshare PCA9685.__init__ + setPWMFreq(50):
    //   MODE1=0x00 ; MODE1=0x10(sleep) ; PRESCALE=121 ; MODE1=0x00 ; wait 5ms ; MODE1=0x80
    localparam [7:0] PRESCALE = 8'd121;   // floor(25e6/4096/50 - 1 + 0.5)
    reg        go; reg [7:0] ra, rd;
    wire       busy;
    i2c_wr8 #(.CLK_HZ(CLK_HZ), .I2C_HZ(I2C_HZ)) u_i2c (
        .clk(clk), .rst(rst), .start(go), .dev(ADDR), .reg_a(ra), .data(rd),
        .busy(busy), .nack(nack), .scl_oe(scl_oe), .sda_oe(sda_oe), .sda_in(sda_in));

    wire [15:0] dummy_us0, dummy_us1;
    wire [11:0] off_pan, off_tilt;
    angle_lut lp (.angle(pan_angle),  .pulse_us(dummy_us0), .pca_off(off_pan));
    angle_lut lt (.angle(tilt_angle), .pulse_us(dummy_us1), .pca_off(off_tilt));

    reg [4:0]  st; reg [2:0] k; reg [31:0] wait_c;
    reg [11:0] wr_pan, wr_tilt; reg pan_ok, tilt_ok;
    reg [11:0] off_cur; reg [7:0] base;
    localparam integer WAIT5MS = (CLK_HZ/1000)*5;
    localparam T_INIT=0, T_ISSUE=1, T_WAITB=2, T_WAIT5=3, T_RUN=4, T_CH=5;
    reg [2:0] init_idx; reg off_req, off_done, off_wr;
    always @(posedge clk) begin
        go <= 1'b0;
        if (rst) begin st <= T_INIT; init_idx <= 0; ready <= 0; pan_ok <= 0; tilt_ok <= 0; wait_c <= 0;
                       off_req <= 0; off_done <= 0; off_wr <= 0; end
        else begin
        if (shutdown) off_req <= 1'b1;
        case (st)
        T_INIT: begin
            case (init_idx)
                0: begin ra <= 8'h00; rd <= 8'h00; end
                1: begin ra <= 8'h00; rd <= 8'h10; end
                2: begin ra <= 8'hFE; rd <= PRESCALE; end
                3: begin ra <= 8'h00; rd <= 8'h00; end
                default: begin ra <= 8'h00; rd <= 8'h80; end
            endcase
            st <= T_ISSUE;
        end
        T_ISSUE: if (!busy) begin go <= 1'b1; st <= T_WAITB; end
        T_WAITB: if (!go && !busy) begin
            if (!ready) begin
                if (init_idx == 3) begin init_idx <= 4; st <= T_WAIT5; wait_c <= 0; end
                else if (init_idx == 4) begin ready <= 1; st <= T_RUN; end
                else begin init_idx <= init_idx + 1; st <= T_INIT; end
            end else if (off_wr) begin
                off_wr <= 1'b0; off_done <= 1'b1; st <= T_RUN;
            end else begin
                if (k == 3) st <= T_RUN; else begin k <= k + 1; st <= T_CH; end
            end
        end
        T_WAIT5: if (wait_c >= WAIT5MS) st <= T_INIT; else wait_c <= wait_c + 1;
        T_RUN: begin
            k <= 0;
            if (!pan_ok || wr_pan != off_pan) begin
                pan_ok <= 1; wr_pan <= off_pan; off_cur <= off_pan; base <= 8'h06 + 4*PAN_CH; st <= T_CH;
            end else if (!tilt_ok || wr_tilt != off_tilt) begin
                tilt_ok <= 1; wr_tilt <= off_tilt; off_cur <= off_tilt; base <= 8'h06 + 4*TILT_CH; st <= T_CH;
            end else if (off_req && !off_done) begin   // 角度都已寫完 (手臂已歸位) 才關閉
                ra <= 8'h01; rd <= 8'h00; off_wr <= 1'b1; st <= T_ISSUE;
            end
        end
        T_CH: begin   // setPWM(ch, 0, off): ON_L, ON_H, OFF_L, OFF_H
            ra <= base + k;
            case (k)
                0, 1: rd <= 8'h00;
                2:    rd <= off_cur[7:0];
                default: rd <= {4'h0, off_cur[11:8]};
            endcase
            st <= T_ISSUE;
        end
        default: st <= T_INIT;
        endcase
        end
    end
endmodule

module ov7670_init #(parameter CLK_HZ = 100_000_000)(
    input  wire clk, input wire rst,
    output wire scl_oe, output wire sda_oe, input wire sda_in,
    output reg  done);
    // VGA 640x480, RGB565 (常見的 OV7670 FPGA 設定)
    function [15:0] rom; input [5:0] i;
        case (i)
            0: rom = 16'h1280;  1: rom = 16'h1280;   // COM7 reset
            2: rom = 16'h1204;  3: rom = 16'h1100;   // RGB, CLKRC
            4: rom = 16'h0C00;  5: rom = 16'h3E00;
            6: rom = 16'h8C00;  7: rom = 16'h0400;
            8: rom = 16'h40D0;  9: rom = 16'h3A04;   // COM15 RGB565 full range
            10: rom = 16'h1438; 11: rom = 16'h4F40;
            12: rom = 16'h5034; 13: rom = 16'h510C;
            14: rom = 16'h5217; 15: rom = 16'h5329;
            16: rom = 16'h5440; 17: rom = 16'h581E;
            18: rom = 16'h3DC0; 19: rom = 16'h1711;
            20: rom = 16'h1861; 21: rom = 16'h32A4;
            22: rom = 16'h1903; 23: rom = 16'h1A7B;
            24: rom = 16'h030A; 25: rom = 16'h13E7;  // COM8: AGC/AWB/AEC on
            default: rom = 16'hFFFF;
        endcase
    endfunction
    reg [5:0] idx; reg go; reg [1:0] st; reg [31:0] w;
    wire busy, nack;
    wire [15:0] e = rom(idx);
    i2c_wr8 #(.CLK_HZ(CLK_HZ), .I2C_HZ(100_000)) u (
        .clk(clk), .rst(rst), .start(go), .dev(7'h21), .reg_a(e[15:8]), .data(e[7:0]),
        .busy(busy), .nack(nack), .scl_oe(scl_oe), .sda_oe(sda_oe), .sda_in(sda_in));
    always @(posedge clk) begin
        go <= 0;
        if (rst) begin idx <= 0; st <= 0; done <= 0; w <= 0; end
        else case (st)
            0: if (e == 16'hFFFF) begin done <= 1; st <= 3; end
               else if (!busy) begin go <= 1; st <= 1; end
            1: if (!go && !busy) begin st <= 2; w <= 0; end
            2: if (w >= CLK_HZ/100) begin idx <= idx + 1; st <= 0; end  // 每筆後等 10 ms (reset 需要)
               else w <= w + 1;
            default: ;
        endcase
    end
endmodule
