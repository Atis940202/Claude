// =====================================================================
// servo.v
//   servo_pwm     : 通用伺服 PWM (以 1 us 為單位)，週期邊界才更新參數，無毛刺
//   feeder_servo  : 取代 RPi.GPIO.PWM(13) 的連續旋轉伺服 (Parallax 900-00008)
//                   原程式: freq = 1000/(pulse+20) Hz, duty = pulse/(pulse+20)
//                   => 週期 = 20 ms + pulse，高電位 = pulse
//                   start_spinner: pulse = 1.54 ms ; stop_spinner: duty 0 (常低)
//   angle_to_us   : Waveshare PCA9685.setRotationAngle 的換算
//                   temp = Angle*(2000/180) + 501 (us)
// =====================================================================
`timescale 1ns/1ps

module servo_pwm #(parameter CLK_HZ = 100_000_000)(
    input  wire        clk, input wire rst,
    input  wire        en,
    input  wire [15:0] period_us,
    input  wire [15:0] pulse_us,
    output reg         pwm);
    localparam integer US = CLK_HZ/1000000;
    reg [31:0] c;  reg [15:0] t, per, pul;  reg on;
    always @(posedge clk) begin
        if (rst) begin c <= 0; t <= 0; per <= 16'd20000; pul <= 0; on <= 1'b0; pwm <= 1'b0; end
        else begin
            if (c == US-1) begin
                c <= 0;
                if (t >= per-1) begin t <= 0; per <= period_us; pul <= pulse_us; on <= en; end
                else t <= t + 1;
            end else c <= c + 1;
            pwm <= on && (t < pul);
        end
    end
endmodule

module feeder_servo #(
    parameter CLK_HZ   = 100_000_000,
    parameter PULSE_US = 1540            // 原專案實測選定 1.54 ms (逆時針)
)(
    input  wire clk, input wire rst,
    input  wire run,                     // 1 = start_spinner, 0 = stop_spinner
    output wire pwm);                    // -> 原 BCM GPIO13
    localparam [31:0] PERIOD = 20000 + PULSE_US, PULSE = PULSE_US;
    servo_pwm #(.CLK_HZ(CLK_HZ)) u (
        .clk(clk), .rst(rst), .en(run),
        .period_us(PERIOD[15:0]), .pulse_us(PULSE[15:0]), .pwm(pwm));
endmodule

// 0..180 度 -> 脈寬 us, 以及 -> PCA9685 OFF 計數 (4096 / 20 ms)
module angle_lut(
    input  wire [7:0]  angle,
    output wire [15:0] pulse_us,
    output wire [11:0] pca_off);
    reg [15:0] us_rom  [0:180];
    reg [11:0] off_rom [0:180];
    integer i;
    initial for (i = 0; i <= 180; i = i + 1) begin
        us_rom[i]  = 501 + (i*2000)/180;                    // int(Angle*(2000/180)+501)
        off_rom[i] = ((501*180 + i*2000)*4096)/(180*20000); // int(pulse*4096/20000)
    end
    wire [7:0] a = (angle > 8'd180) ? 8'd180 : angle;
    assign pulse_us = us_rom[a];
    assign pca_off  = off_rom[a];
endmodule
