// =====================================================================
// sorter_ctrl.v  -  對應 CoinSorter.start_job / dump_coin / reset / shutdown
//
//  原 Python 流程                                  本 FSM
//  ---------------------------------------------   ---------------------------
//  按 start -> 執行緒啟動 (只能啟動一次)            S_IDLE --start--> S_SPIN
//  start_spinner(); 連續拍照直到偵測到硬幣          S_SPIN : feeder 運轉
//  偵測到硬幣 -> stop_spinner()                    -> S_VOTE : feeder 停止
//  持續分類, 某一種先得 3 票 -> 計數 + dump_coin     votes[type]==3 -> S_DUMP*
//  連續 3 次 empty -> 重新啟動 spinner              empties==3 -> S_SPIN
//  dump_coin: pan->角度, 0.2s, tilt 120, 0.5s,      S_D_PAN / S_D_W1 / S_D_TILT /
//             tilt 20, 0.2s, pan 90                 S_D_UP / S_D_W3
//  reset: 計數歸零 (不停止分揀)                     btn_reset
//  quit : 手臂歸位, spinner 停, 結束程式             S_HALT (需 FPGA reset 才能重啟)
//  每張快照 ~0.3-0.4 s (相機暖機)                  SNAP_MS: 兩次採計結果的最小間隔
// =====================================================================
`timescale 1ns/1ps

module sorter_ctrl #(
    parameter CLK_HZ   = 100_000_000,
    parameter SNAP_MS  = 350,     // 原專案每張照片約 0.3~0.4 s
    parameter T_PAN_MS = 200,     // time.sleep(0.2)
    parameter T_TILT_MS= 500,     // time.sleep(0.5)
    parameter T_UP_MS  = 200,     // time.sleep(0.2)
    parameter VOTES    = 3,
    parameter EMPTIES  = 3
)(
    input  wire        clk, input wire rst,
    input  wire        btn_start, input wire btn_reset, input wire btn_quit,   // 單脈衝
    input  wire        res_valid,           // 視覺結果 (單脈衝, 已同步)
    input  wire [2:0]  res_type,            // 0 empty 1 penny 2 nickel 3 dime 4 quarter
    output reg         spinner_run,
    output reg  [7:0]  pan_angle,
    output reg  [7:0]  tilt_angle,
    output reg  [15:0] n_penny, output reg [15:0] n_nickel,
    output reg  [15:0] n_dime,  output reg [15:0] n_quarter,
    output wire [19:0] total_cents,
    output reg  [3:0]  state,
    output reg         sorted_pulse,        // 每分揀一枚 -> UART log
    output reg  [2:0]  sorted_type);

    localparam S_IDLE=0, S_SPIN=1, S_VOTE=2, S_D_PAN=3, S_D_W1=4, S_D_TILT=5,
               S_D_UP=6, S_D_W3=7, S_HALT=8;
    localparam [7:0] PAN_REST = 8'd90, TILT_REST = 8'd20, TILT_DROP = 8'd120;

    assign total_cents = n_penny + 5*n_nickel + 10*n_dime + 25*n_quarter;

    // 1 ms 時基
    wire tick;
    ms_tick #(.CLK_HZ(CLK_HZ)) u_t (.clk(clk), .rst(rst), .tick(tick));
    reg [15:0] ms, snap_ms;

    // 取樣節流: 模擬原系統每 SNAP_MS 才有一張照片
    wire snap_ok = (snap_ms >= SNAP_MS);
    wire take    = res_valid && snap_ok;

    reg [1:0] v_p, v_n, v_d, v_q, v_e;
    reg [2:0] dtype;

    function [7:0] pan_of; input [2:0] t;
        case (t) 3'd1: pan_of = 8'd0;    // penny
                 3'd2: pan_of = 8'd60;   // nickel
                 3'd3: pan_of = 8'd120;  // dime
                 default: pan_of = 8'd180; // quarter
        endcase
    endfunction

    always @(posedge clk) begin
        sorted_pulse <= 1'b0;
        if (rst) begin
            state <= S_IDLE; spinner_run <= 0; pan_angle <= PAN_REST; tilt_angle <= TILT_REST;
            n_penny <= 0; n_nickel <= 0; n_dime <= 0; n_quarter <= 0;
            ms <= 0; snap_ms <= 0; {v_p, v_n, v_d, v_q, v_e} <= 0; dtype <= 0;
        end else begin
            if (tick) begin ms <= ms + 1; if (!snap_ok) snap_ms <= snap_ms + 1; end
            if (take) snap_ms <= 0;

            // reset 按鈕: 只清計數, 任何狀態皆有效 (與原程式相同)
            if (btn_reset) begin n_penny <= 0; n_nickel <= 0; n_dime <= 0; n_quarter <= 0; end

            if (btn_quit && state != S_HALT) begin
                state <= S_HALT; spinner_run <= 0; pan_angle <= PAN_REST; tilt_angle <= TILT_REST;
            end else case (state)
            S_IDLE: if (btn_start) begin state <= S_SPIN; spinner_run <= 1; end
            S_SPIN: if (take && res_type != 3'd0) begin
                spinner_run <= 0; state <= S_VOTE; {v_p, v_n, v_d, v_q, v_e} <= 0;
            end
            S_VOTE: if (take) begin
                case (res_type)
                    3'd0: if (v_e == EMPTIES-1) begin state <= S_SPIN; spinner_run <= 1; end
                          else v_e <= v_e + 1;
                    3'd1: if (v_p == VOTES-1) begin dtype <= 3'd1; state <= S_D_PAN; end else v_p <= v_p + 1;
                    3'd2: if (v_n == VOTES-1) begin dtype <= 3'd2; state <= S_D_PAN; end else v_n <= v_n + 1;
                    3'd3: if (v_d == VOTES-1) begin dtype <= 3'd3; state <= S_D_PAN; end else v_d <= v_d + 1;
                    default: if (v_q == VOTES-1) begin dtype <= 3'd4; state <= S_D_PAN; end else v_q <= v_q + 1;
                endcase
            end
            S_D_PAN: begin   // increment_type_count + 開始 dump_coin
                case (dtype)
                    3'd1: n_penny   <= n_penny + 1;
                    3'd2: n_nickel  <= n_nickel + 1;
                    3'd3: n_dime    <= n_dime + 1;
                    default: n_quarter <= n_quarter + 1;
                endcase
                sorted_pulse <= 1'b1; sorted_type <= dtype;
                pan_angle <= pan_of(dtype); ms <= 0; state <= S_D_W1;
            end
            S_D_W1:   if (ms >= T_PAN_MS)  begin tilt_angle <= TILT_DROP; ms <= 0; state <= S_D_TILT; end
            S_D_TILT: if (ms >= T_TILT_MS) begin tilt_angle <= TILT_REST; ms <= 0; state <= S_D_UP; end
            S_D_UP:   if (ms >= T_UP_MS)   begin pan_angle <= PAN_REST; state <= S_D_W3; end
            S_D_W3:   begin state <= S_SPIN; spinner_run <= 1; snap_ms <= 0; end
            S_HALT: ;
            default: state <= S_IDLE;
            endcase
        end
    end
endmodule
