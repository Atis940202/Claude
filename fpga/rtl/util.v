// =====================================================================
// util.v  -  通用小模組 (Verilog-2001, 廠商無關)
//   btn_debounce : 按鈕去彈跳 + 上升沿單脈衝
//   ms_tick      : 1 ms 時基
//   pulse_cdc    : toggle 式跨時脈域 (CDC) 同步
//   seq_div      : 無號循序除法器 (W 個週期)
//   isqrt        : 循序整數平方根
//   uart_tx      : 8N1 UART 傳送
//   bin2bcd      : Double-dabble 二進位轉 BCD (組合邏輯)
// =====================================================================
`timescale 1ns/1ps

module btn_debounce #(
    parameter CLK_HZ     = 100_000_000,
    parameter MS         = 10,
    parameter ACTIVE_LOW = 0
)(
    input  wire clk,
    input  wire rst,
    input  wire btn_in,
    output reg  pressed          // 一個 clk 的脈衝
);
    localparam integer N = (CLK_HZ/1000)*MS;
    reg [1:0]  s;
    reg        stable;
    reg [31:0] cnt;
    always @(posedge clk) begin
        s       <= {s[0], btn_in ^ ACTIVE_LOW[0]};
        pressed <= 1'b0;
        if (rst) begin
            stable <= 1'b0; cnt <= 0;
        end else if (s[1] != stable) begin
            if (cnt >= N) begin
                stable  <= s[1];
                cnt     <= 0;
                pressed <= s[1];
            end else cnt <= cnt + 1;
        end else cnt <= 0;
    end
endmodule

module ms_tick #(parameter CLK_HZ = 100_000_000)(
    input  wire clk, input wire rst, output reg tick);
    localparam integer N = CLK_HZ/1000;
    reg [31:0] c;
    always @(posedge clk) begin
        tick <= 1'b0;
        if (rst) c <= 0;
        else if (c == N-1) begin c <= 0; tick <= 1'b1; end
        else c <= c + 1;
    end
endmodule

// 來源端每次事件翻轉 src_toggle；目的端得到單一脈衝
module pulse_cdc(
    input  wire dst_clk, input wire rst,
    input  wire src_toggle,
    output wire dst_pulse);
    reg [2:0] s;
    always @(posedge dst_clk) s <= rst ? 3'b0 : {s[1:0], src_toggle};
    assign dst_pulse = s[2] ^ s[1];
endmodule

module seq_div #(parameter W = 32)(
    input  wire         clk, input wire rst,
    input  wire         start,
    input  wire [W-1:0] num,
    input  wire [W-1:0] den,
    output reg  [W-1:0] quo,
    output reg          busy,
    output reg          done);
    reg [W-1:0] rem, n, d;
    reg [$clog2(W+1)-1:0] k;
    wire [W:0] trial = {rem[W-2:0], n[W-1]} - {1'b0, d};
    always @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin busy <= 1'b0; quo <= 0; end
        else if (start && !busy) begin
            busy <= 1'b1; rem <= 0; n <= num; d <= den; k <= W; quo <= 0;
        end else if (busy) begin
            if (!trial[W]) begin rem <= trial[W-1:0]; quo <= {quo[W-2:0], 1'b1}; end
            else begin           rem <= {rem[W-2:0], n[W-1]}; quo <= {quo[W-2:0], 1'b0}; end
            n <= {n[W-2:0], 1'b0};
            k <= k - 1;
            if (k == 1) begin busy <= 1'b0; done <= 1'b1; end
        end
    end
endmodule

// floor(sqrt(x)), x 為 W 位元 (W 偶數)，輸出 W/2 位元
module isqrt #(parameter W = 32)(
    input  wire           clk, input wire rst,
    input  wire           start,
    input  wire [W-1:0]   x,
    output reg  [W/2-1:0] root,
    output reg            busy,
    output reg            done);
    reg [W-1:0] op, res, one;
    always @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin busy <= 1'b0; root <= 0; end
        else if (start && !busy) begin
            op <= x; res <= 0; one <= {2'b01, {(W-2){1'b0}}}; busy <= 1'b1;
        end else if (busy) begin
            if (one == 0) begin
                root <= res[W/2-1:0]; busy <= 1'b0; done <= 1'b1;
            end else begin
                if (op >= res + one) begin
                    op  <= op - (res + one);
                    res <= (res >> 1) + one;
                end else res <= res >> 1;
                one <= one >> 2;
            end
        end
    end
endmodule

module uart_tx #(parameter CLK_HZ = 100_000_000, parameter BAUD = 115200)(
    input  wire clk, input wire rst,
    input  wire       send,
    input  wire [7:0] data,
    output reg        tx,
    output wire       busy);
    localparam integer DIV = CLK_HZ/BAUD;
    reg [31:0] c; reg [3:0] bitn; reg [9:0] sh; reg act;
    assign busy = act;
    always @(posedge clk) begin
        if (rst) begin tx <= 1'b1; act <= 1'b0; end
        else if (!act) begin
            tx <= 1'b1;
            if (send) begin sh <= {1'b1, data, 1'b0}; act <= 1'b1; c <= 0; bitn <= 0; end
        end else begin
            tx <= sh[0];
            if (c == DIV-1) begin
                c <= 0; sh <= {1'b1, sh[9:1]}; bitn <= bitn + 1;
                if (bitn == 9) act <= 1'b0;
            end else c <= c + 1;
        end
    end
endmodule

// 20 位元二進位 -> 6 位 BCD (最大 999999)
module bin2bcd20(input wire [19:0] bin, output reg [23:0] bcd);
    integer i, j;
    always @* begin
        bcd = 24'd0;
        for (i = 19; i >= 0; i = i - 1) begin
            for (j = 0; j < 6; j = j + 1)
                if (bcd[j*4 +: 4] >= 5) bcd[j*4 +: 4] = bcd[j*4 +: 4] + 3;
            bcd = {bcd[22:0], bin[i]};
        end
    end
endmodule
