// =====================================================================
// vga_ui.v  -  取代 PiTFT (320x240, pygame) 畫面
//   以 640x480@60Hz VGA 輸出，邏輯座標 320x240 放大 2 倍，版面與原 draw() 相同:
//     "Penny: %d"   topleft (40,10)     "Dime: %d"    topleft (160,10)
//     "Nickel: %d"  topleft (40,30)     "Quarter: %d" topleft (160,30)
//     "$ %.2f"      center (160,120)  (my_font_big, 100 pt -> 4 倍字)
//     start / reset / quit  center (40,220) (160,220) (280,220)  <- 板上三顆按鈕
// =====================================================================
`timescale 1ns/1ps

module vga_ui #(
    parameter CLK_HZ    = 100_000_000,
    parameter FONT_FILE = "font8x16.mem"
)(
    input  wire        clk, input wire rst,
    input  wire [15:0] n_penny, input wire [15:0] n_nickel,
    input  wire [15:0] n_dime,  input wire [15:0] n_quarter,
    input  wire [19:0] total_cents,
    input  wire [3:0]  state,
    output reg  [3:0]  vga_r, output reg [3:0] vga_g, output reg [3:0] vga_b,
    output reg         hsync, output reg vsync);

    localparam integer DIV = (CLK_HZ/25_000_000 < 1) ? 1 : CLK_HZ/25_000_000;
    reg [7:0] dc; wire pe = (dc == DIV-1);
    always @(posedge clk) dc <= (rst || pe) ? 8'd0 : dc + 1;

    reg [9:0] hc, vc;
    always @(posedge clk)
        if (rst) begin hc <= 0; vc <= 0; end
        else if (pe) begin
            if (hc == 799) begin hc <= 0; vc <= (vc == 524) ? 10'd0 : vc + 1; end
            else hc <= hc + 1;
        end

    reg [7:0] font [0:1535];
    initial $readmemh(FONT_FILE, font);

    // ---- 數字轉 BCD ----
    wire [23:0] bp, bn, bd, bq, bt;
    bin2bcd20 c0 (.bin({4'd0, n_penny}),   .bcd(bp));
    bin2bcd20 c1 (.bin({4'd0, n_nickel}),  .bcd(bn));
    bin2bcd20 c2 (.bin({4'd0, n_dime}),    .bcd(bd));
    bin2bcd20 c3 (.bin({4'd0, n_quarter}), .bcd(bq));
    bin2bcd20 c4 (.bin(total_cents),       .bcd(bt));

    function [2:0] ndig; input [23:0] v;   // 有效位數 (至少 1)
        ndig = (v[23:20]!=0) ? 6 : (v[19:16]!=0) ? 5 : (v[15:12]!=0) ? 4 :
               (v[11:8] !=0) ? 3 : (v[7:4]  !=0) ? 2 : 1;
    endfunction
    function [7:0] dch; input [23:0] v; input [2:0] pos;  // 第 pos 位 (0 = 個位)
        dch = 8'h30 + ((v >> (pos*4)) & 4'hF);
    endfunction

    // 行定義: id 0 Penny 1 Dime 2 Nickel 3 Quarter 4 total 5 start 6 reset 7 quit
    function [7:0] label_ch; input [2:0] id; input [3:0] k;
        reg [8*9-1:0] s;
        begin
            case (id)
                0: s = "Penny: ";  1: s = "Dime: ";   2: s = "Nickel: "; 3: s = "Quarter: ";
                5: s = "start";    6: s = "reset";    7: s = "quit";     default: s = "$ ";
            endcase
            label_ch = s[8*(llen(id)-1-k) +: 8];
        end
    endfunction
    function [3:0] llen; input [2:0] id;
        case (id) 0: llen = 7; 1: llen = 6; 2: llen = 8; 3: llen = 9;
                  5: llen = 5; 6: llen = 5; 7: llen = 4; default: llen = 2; endcase
    endfunction

    wire [8:0] lx = hc[9:1];
    wire [8:0] ly = vc[9:1];

    // 依 y 區段與 x 選行; left=1 為 topleft 對齊, 否則中心對齊; sc = 放大位移 (0: 8x16, 2: 32x64)
    reg [2:0] id; reg vis_line; reg [8:0] ax, y0; reg left; reg [1:0] sc;
    always @* begin
        vis_line = 1'b1; left = 1'b1; sc = 2'd0; id = 0; ax = 0; y0 = 0;
        if      (ly >= 12  && ly < 28)  begin id = (lx < 160) ? 3'd0 : 3'd1; ax = (lx < 160) ? 9'd40 : 9'd160; y0 = 12; end
        else if (ly >= 32  && ly < 48)  begin id = (lx < 160) ? 3'd2 : 3'd3; ax = (lx < 160) ? 9'd40 : 9'd160; y0 = 32; end
        else if (ly >= 88  && ly < 152) begin id = 3'd4; ax = 160; y0 = 88; left = 1'b0; sc = 2'd2; end
        else if (ly >= 212 && ly < 228) begin
            left = 1'b0;
            id = (lx < 106) ? 3'd5 : (lx < 212) ? 3'd6 : 3'd7;
            ax = (lx < 106) ? 9'd40 : (lx < 212) ? 9'd160 : 9'd280; y0 = 212; end
        else vis_line = 1'b0;
    end

    reg [23:0] bv; reg [2:0] nd;
    always @* begin
        case (id) 0: bv = bp; 1: bv = bd; 2: bv = bn; 3: bv = bq; default: bv = bt; endcase
        nd = ndig(bv);
        if (id == 4 && nd < 3) nd = 3;               // 至少 "0.xx"
    end
    // 字串長度
    wire [4:0] slen = (id >= 5) ? llen(id) :
                      (id == 4) ? 2 + nd + 1 :       // "$ " + 整數(nd-2) + "." + 2
                                  llen(id) + nd;
    wire [10:0] pxw = {6'd0, slen} << (3 + sc);      // 字串寬 (邏輯像素)
    wire signed [11:0] sx  = left ? $signed({3'b0, ax}) : $signed({3'b0, ax}) - $signed({1'b0, pxw} >> 1);
    wire signed [11:0] rel = $signed({3'b0, lx}) - sx;
    wire [5:0] ci   = rel >>> (3 + sc);
    wire [2:0] gcol = rel >>> sc;
    wire [3:0] grow = (ly - y0) >> sc;

    reg [7:0] ch;
    always @* begin
        ch = 8'h20;
        if (id >= 5)                    ch = label_ch(id, ci[3:0]);
        else if (id == 4) begin
            if (ci < 2)                 ch = label_ch(4, ci[3:0]);
            else if (ci < 2 + nd - 2)   ch = dch(bv, nd - 1 - (ci - 2));
            else if (ci == 2 + nd - 2)  ch = ".";
            else                        ch = dch(bv, 2 + nd - ci);   // 小數 2 位
        end else begin
            if (ci < llen(id))          ch = label_ch(id, ci[3:0]);
            else                        ch = dch(bv, llen(id) + nd - 1 - ci);
        end
    end
    wire in_str = vis_line && (rel >= 0) && (ci < slen);
    wire [7:0] glyph = font[(ch - 8'd32) * 16 + grow];
    wire pix_on = in_str && glyph[7 - gcol];
    wire active = (hc < 640) && (vc < 480);

    always @(posedge clk) if (pe) begin
        hsync <= ~(hc >= 656 && hc < 752);
        vsync <= ~(vc >= 490 && vc < 492);
        {vga_r, vga_g, vga_b} <= (active && pix_on) ? 12'hFFF : 12'h000;
    end
endmodule
