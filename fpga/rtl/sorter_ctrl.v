// =====================================================================
// sorter_ctrl.v  -  對應 CoinSorter.start_job / put_coin / dump_coin / reset / shutdown
//
//  原 Python (start_job)                              本 FSM
//  ------------------------------------------------   ---------------------------------
//  for img in snapshots: if type != EMPTY: break      S_SPIN : 任何非 empty (含 unstable)
//  stop_spinner()                                      -> S_VOTE, spinner 停止
//  counter[t] += 1 (累計, 非連續)                      v_* 計數 (unstable 不計票)
//  EMPTY 累計 3 次 -> break -> start_spinner()          -> S_SPIN
//  某型別累計 3 次 -> increment + put_coin + UI         -> S_D_PAN
//  dump_coin(angle):                                   FAST=1 (預設, 以手臂物理極限為準):
//    setRotationAngle(1, angle); sleep(0.2)              pan 到位時間 = |Δ|*MS_PER_DEG + SETTLE
//    setRotationAngle(0, 120);   sleep(0.5)              tilt 下降 + COIN_SLIDE_MS 讓硬幣滑出
//    setRotationAngle(0, 20);    sleep(0.2)              tilt 上升與 pan 回 90 同時進行
//    setRotationAngle(1, 90)                             spinner 在回程開始時就重新啟動
//  start_spinner()  (pan 90 送出後立即)                  (與原程式相同: 不等手臂回到原位)
//                                                      FAST=0: 原程式固定 0.2 / 0.5 / 0.2 s
//  shutdown: die=True 後執行緒會先把手上這枚做完       quit 在 S_VOTE / 倒幣中按下 -> 做完再停
//            arm 歸位, exit_PCA9685, spinner 停           S_HALT, pca_off 脈衝
// =====================================================================
`timescale 1ns/1ps

module sorter_ctrl #(
    parameter CLK_HZ   = 100_000_000,
    parameter FAST     = 1,       // 1 = 依伺服速度計算最短等待; 0 = 原程式固定延遲
    parameter SNAP_MS  = 0,       // 兩次採計結果的最小間隔 (0 = 每張影格都採計)
    // --- FAST=1: 手臂物理參數 (SG90 約 0.1~0.12 s/60° => 2 ms/°) ---
    parameter MS_PER_DEG    = 2,
    parameter SETTLE_MS     = 30,  // 伺服到位後的穩定時間
    parameter COIN_SLIDE_MS = 120, // 平台傾斜到 120° 後硬幣滑出所需時間
    // --- FAST=0: 原程式 time.sleep ---
    parameter T_PAN_MS = 200, parameter T_TILT_MS = 500, parameter T_UP_MS = 200,
    parameter VOTES    = 3,
    parameter EMPTIES  = 3
)(
    input  wire        clk, input wire rst,
    input  wire        btn_start, input wire btn_reset, input wire btn_quit,   // 單脈衝
    input  wire        res_valid,           // 視覺結果 (單脈衝, 已同步)
    input  wire [2:0]  res_type,            // 0 empty 1 penny 2 nickel 3 dime 4 quarter 5 unstable
    output reg         spinner_run,
    output reg  [7:0]  pan_angle,
    output reg  [7:0]  tilt_angle,
    output reg  [15:0] n_penny, output reg [15:0] n_nickel,
    output reg  [15:0] n_dime,  output reg [15:0] n_quarter,
    output wire [19:0] total_cents,
    output reg  [3:0]  state,
    output reg         pca_off,             // exit_PCA9685()
    output reg         sorted_pulse,        // 每分揀一枚 -> UART log
    output reg  [2:0]  sorted_type);

    localparam S_IDLE=0, S_SPIN=1, S_VOTE=2, S_D_PAN=3, S_D_W1=4, S_D_TILT=5,
               S_D_UP=6, S_D_W3=7, S_HALT=8;
    localparam [7:0] PAN_REST = 8'd90, TILT_REST = 8'd20, TILT_DROP = 8'd120;
    localparam integer TILT_MS = (TILT_DROP - TILT_REST) * MS_PER_DEG;

    assign total_cents = n_penny + 5*n_nickel + 10*n_dime + 25*n_quarter;

    wire tick;
    ms_tick #(.CLK_HZ(CLK_HZ)) u_t (.clk(clk), .rst(rst), .tick(tick));
    reg [15:0] ms, snap_ms, wait_ms;
    wire snap_ok = (snap_ms >= SNAP_MS);
    wire take    = res_valid && snap_ok;

    reg [1:0] v_p, v_n, v_d, v_q, v_e;
    reg [2:0] dtype;
    reg       quit_req;

    function [7:0] pan_of; input [2:0] t;
        case (t) 3'd1: pan_of = 8'd0;      // put_coin: penny
                 3'd2: pan_of = 8'd60;     // nickel
                 3'd3: pan_of = 8'd120;    // dime
                 default: pan_of = 8'd180; // quarter
        endcase
    endfunction
    function [15:0] travel; input [7:0] a; input [7:0] b;   // 伺服行程時間
        travel = ((a > b) ? (a - b) : (b - a)) * MS_PER_DEG + SETTLE_MS;
    endfunction
    wire [15:0] t_pan  = FAST ? travel(pan_of(dtype), PAN_REST) : T_PAN_MS;
    wire [15:0] t_tilt = FAST ? TILT_MS + COIN_SLIDE_MS         : T_TILT_MS;
    wire [15:0] t_ret  = FAST ? ((travel(pan_of(dtype), PAN_REST) > TILT_MS + SETTLE_MS) ?
                                  travel(pan_of(dtype), PAN_REST) : TILT_MS + SETTLE_MS)
                              : T_UP_MS;

    always @(posedge clk) begin
        sorted_pulse <= 1'b0; pca_off <= 1'b0;
        if (rst) begin
            state <= S_IDLE; spinner_run <= 0; pan_angle <= PAN_REST; tilt_angle <= TILT_REST;
            n_penny <= 0; n_nickel <= 0; n_dime <= 0; n_quarter <= 0; quit_req <= 0;
            ms <= 0; snap_ms <= 0; {v_p, v_n, v_d, v_q, v_e} <= 0; dtype <= 0;
        end else begin
            if (tick) begin ms <= ms + 1; if (!snap_ok) snap_ms <= snap_ms + 1; end
            if (take) snap_ms <= 0;

            // reset: 只清計數, 任何狀態皆有效 (coin_sorter.reset(); update_UI())
            if (btn_reset) begin n_penny <= 0; n_nickel <= 0; n_dime <= 0; n_quarter <= 0; end
            if (btn_quit)  quit_req <= 1'b1;

            case (state)
            S_IDLE: if (quit_req) state <= S_HALT;
                    else if (btn_start) begin state <= S_SPIN; spinner_run <= 1; end
            S_SPIN: if (quit_req) begin                 // 偵測迴圈中檢查 self.die
                        state <= S_HALT; spinner_run <= 0; pan_angle <= PAN_REST; tilt_angle <= TILT_REST; pca_off <= 1;
                    end else if (take && res_type != 3'd0) begin
                        spinner_run <= 0; state <= S_VOTE; {v_p, v_n, v_d, v_q, v_e} <= 0;
                    end
            S_VOTE: if (take) begin
                case (res_type)
                    3'd0: if (v_e == EMPTIES-1) begin state <= S_SPIN; spinner_run <= 1; end
                          else v_e <= v_e + 1;
                    3'd1: if (v_p == VOTES-1) begin dtype <= 3'd1; state <= S_D_PAN; end else v_p <= v_p + 1;
                    3'd2: if (v_n == VOTES-1) begin dtype <= 3'd2; state <= S_D_PAN; end else v_n <= v_n + 1;
                    3'd3: if (v_d == VOTES-1) begin dtype <= 3'd3; state <= S_D_PAN; end else v_d <= v_d + 1;
                    3'd4: if (v_q == VOTES-1) begin dtype <= 3'd4; state <= S_D_PAN; end else v_q <= v_q + 1;
                    default: ;                            // unstable: 不計票
                endcase
            end
            S_D_PAN: begin   // increment_type_count + put_coin
                case (dtype)
                    3'd1: n_penny   <= n_penny + 1;
                    3'd2: n_nickel  <= n_nickel + 1;
                    3'd3: n_dime    <= n_dime + 1;
                    default: n_quarter <= n_quarter + 1;
                endcase
                sorted_pulse <= 1'b1; sorted_type <= dtype;
                pan_angle <= pan_of(dtype); ms <= 0; wait_ms <= t_pan; state <= S_D_W1;
            end
            S_D_W1:   if (ms >= wait_ms) begin tilt_angle <= TILT_DROP; ms <= 0; wait_ms <= t_tilt; state <= S_D_TILT; end
            S_D_TILT: if (ms >= wait_ms) begin
                          tilt_angle <= TILT_REST; ms <= 0; wait_ms <= t_ret;
                          if (FAST) begin pan_angle <= PAN_REST; spinner_run <= !quit_req; end
                          state <= S_D_UP;
                      end
            S_D_UP:   if (ms >= wait_ms) begin
                          pan_angle <= PAN_REST; state <= S_D_W3;
                          if (!FAST) spinner_run <= !quit_req;   // 原程式: pan 90 後立即 start_spinner
                      end
            S_D_W3:   begin
                          snap_ms <= 0;
                          if (quit_req) begin state <= S_HALT; spinner_run <= 0; pca_off <= 1; end
                          else begin state <= S_SPIN; spinner_run <= 1; end
                      end
            S_HALT:   spinner_run <= 0;
            default:  state <= S_IDLE;
            endcase
        end
    end
endmodule
