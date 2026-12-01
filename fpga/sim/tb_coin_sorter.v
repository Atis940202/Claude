// =====================================================================
// tb_coin_sorter.v - 全系統模擬 (Icarus Verilog)
//   * OV7670 時序模型播放 frames.mem (320x240 RGB565)
//   * 機構模型: spinner 轉動 30 ms 後掉下一枚硬幣; 手臂 tilt=120 時硬幣倒入貨箱
//   * PCA9685 I2C 解碼器: 顯示每次寫入, 追蹤 pan/tilt OFF 計數
//   * 擷取一張 VGA 畫面 -> sim/vga_frame.ppm
//   時間縮放: CLK_HZ = 1 MHz (1 ms = 1000 clk)
// =====================================================================
`timescale 1ns/1ps
module tb;
    localparam W = 320, H = 240;
    reg clk = 0;  always #5 clk = ~clk;        // "1 MHz" (縮放)
    reg pclk = 0; always #0.8 pclk = ~pclk;        // 影格 = 263*784*1.6ns ≈ 330 us = 33 ms (縮放後 30 fps)
    reg rst_btn = 1, b_start = 0, b_reset = 0, b_quit = 0;

    // ---------------- 相機模型 ----------------
    reg [15:0] frames [0:5*W*H-1];
    initial $readmemh("frames.mem", frames);
    integer cur_frame = 0;
    reg vs = 1, hr = 0; reg [7:0] cd = 0;
    integer fx, fy, ln, lat;
    initial begin
        forever begin
            lat = cur_frame;                                   // 每張影格開始時鎖定內容
            vs = 1; repeat (3*784) @(negedge pclk);
            vs = 0; repeat (17*784) @(negedge pclk);
            for (fy = 0; fy < H; fy = fy + 1) begin
                for (fx = 0; fx < W; fx = fx + 1) begin
                    hr = 1; cd = frames[lat*W*H + fy*W + fx][15:8]; @(negedge pclk);
                    cd = frames[lat*W*H + fy*W + fx][7:0];       @(negedge pclk);
                end
                hr = 0; repeat (144) @(negedge pclk);
            end
            repeat (10*784) @(negedge pclk);
        end
    end

    wire cam_xclk, cam_rst_n, cam_pwdn, feeder, pan_pwm, tilt_pwm, hs, vsy, txd;
    wire [3:0] vr, vg, vb; wire [15:0] led;
    tri1 cam_scl, cam_sda, pca_scl, pca_sda;       // 上拉

    coin_sorter_top #(
        .CLK_HZ(1_000_000), .PCLK_HZ(2_000_000), .BAUD(100_000), .I2C_HZ(50_000),
        .CROP_X0(40), .CROP_X1(280), .CROP_Y0(20), .CROP_Y1(220),
        .DEBOUNCE_MS(1)
    ) dut (
        .clk(clk), .rst_btn(rst_btn), .btn_start(b_start), .btn_reset(b_reset), .btn_quit(b_quit),
        .sw_dump(1'b0), .sw_label(2'd0),
        .cam_xclk(cam_xclk), .cam_pclk(pclk), .cam_vsync(vs), .cam_href(hr), .cam_d(cd),
        .cam_rst_n(cam_rst_n), .cam_pwdn(cam_pwdn), .cam_scl(cam_scl), .cam_sda(cam_sda),
        .feeder_pwm(feeder), .pca_scl(pca_scl), .pca_sda(pca_sda), .pan_pwm(pan_pwm), .tilt_pwm(tilt_pwm),
        .vga_r(vr), .vga_g(vg), .vga_b(vb), .vga_hs(hs), .vga_vs(vsy), .uart_txd(txd), .led(led));

`ifdef ORIG_TIMING   // 原專題時序: 固定 0.2/0.5/0.2 s, 每 350 ms 才採計一張 (模擬 picamera 拍照)
    defparam dut.FAST = 0;
    defparam dut.SNAP_MS = 350;
`endif
    // ---------------- PCA9685 I2C 解碼 ----------------
    reg [7:0] sh; integer nb, bc; reg [7:0] rega, regd; reg in_tx;
    reg [7:0] pca_regs [0:255];
    always @(negedge pca_sda) if (pca_scl) begin in_tx = 1; nb = 0; bc = 0; end
    always @(posedge pca_sda) if (pca_scl && in_tx) begin
        in_tx = 0;
        pca_regs[rega] = regd;
        if (rega == 8'h00 || rega == 8'hFE || rega == 8'h01) $display("[%0t] PCA9685 init  reg %02h <= %02h", $time, rega, regd);
        if (rega == 8'h08 || rega == 8'h0C || rega == 8'h09 || rega == 8'h0D)
            if (rega == 8'h0D || rega == 8'h09)
                $display("[%0t] PCA9685 ch%0d OFF = %0d", $time, (rega == 8'h0D),
                         {pca_regs[rega][3:0], pca_regs[rega-1]});
    end
    always @(posedge pca_scl) if (in_tx) begin
        if (bc < 8) begin sh = {sh[6:0], pca_sda}; bc = bc + 1; end
        else begin                      // ACK 位元
            bc = 0;
            if (nb == 1) rega = sh; else if (nb == 2) regd = sh;
            nb = nb + 1;
        end
    end

    // ---------------- 機構模型 + 測試流程 ----------------
    integer coin_seq [0:3]; integer ci, spin_ms;
    integer now_ms = 0, t_land = 0, t_cyc0 = 0;
    always @(posedge clk) if (dut.u_ctrl.tick) now_ms = now_ms + 1;
    initial begin coin_seq[0] = 1; coin_seq[1] = 2; coin_seq[2] = 3; coin_seq[3] = 4; end
    task press(input integer which); begin       // 0 start 1 reset 2 quit
        case (which) 0: b_start = 1; 1: b_reset = 1; default: b_quit = 1; endcase
        #(2_000*10);
        b_start = 0; b_reset = 0; b_quit = 0;
        #(2_000*10);
    end endtask

    integer fd, px, errors = 0;
    task grab_vga; integer xx, yy; begin
        fd = $fopen("vga_frame.ppm", "w"); $fwrite(fd, "P3\n640 480\n15\n");
        @(posedge vsy); @(negedge vsy); @(posedge vsy);            // 對齊影格起點
        while (!(dut.u_vga.hc == 0 && dut.u_vga.vc == 0)) @(posedge clk);
        for (yy = 0; yy < 525; yy = yy + 1)
            for (xx = 0; xx < 800; xx = xx + 1) begin
                @(posedge clk); #1;
                if (dut.u_vga.hc >= 1 && dut.u_vga.hc <= 640 && dut.u_vga.vc < 480)
                    $fwrite(fd, "%0d %0d %0d\n", vr, vg, vb);
                else if (dut.u_vga.hc == 0 && dut.u_vga.vc < 480 && yy > 0) ;
            end
        $fclose(fd);
    end endtask

    initial begin
        $display("==== FPGA Coin Sorter simulation ====");
        #(5_000*10) rst_btn = 0;
        #(10_000*10);
        press(0);
        $display("[%0t] START pressed, state=%0d", $time, dut.state);
        for (ci = 0; ci < 4; ci = ci + 1) begin
            // feeder 轉動一段時間後硬幣滑到平台
            wait (dut.state == 1);                       // 手臂回到原位、S_SPIN
            spin_ms = 0;
            while (spin_ms < 30) begin @(posedge clk); if (dut.spin && dut.u_ctrl.tick) spin_ms = spin_ms + 1; end
            cur_frame = coin_seq[ci]; t_land = now_ms;
            $display("[%0t] coin #%0d (%s) lands on platform", $time, ci,
                     ci==0 ? "penny" : ci==1 ? "nickel" : ci==2 ? "dime" : "quarter");
            wait (dut.tilt == 8'd120);
            $display("[%0t] arm dumps coin: pan=%0d tilt=%0d  counts P=%0d N=%0d D=%0d Q=%0d total=%0d c  (落下->傾倒 %0d ms)",
                     $time, dut.pan, dut.tilt, dut.np, dut.nn, dut.nd, dut.nq, dut.total, now_ms - t_land);
            t_cyc0 = now_ms;
            cur_frame = 0;
            wait (dut.state == 1);
            $display("        手臂回到原位, 倒幣週期 %0d ms; 每枚總計 %0d ms", now_ms - t_cyc0, now_ms - t_land);
        end
        wait (dut.spin);
        #(30_000*10);
        $display("---- final: P=%0d N=%0d D=%0d Q=%0d  total=$%0d.%02d", dut.np, dut.nn, dut.nd, dut.nq,
                 dut.total/100, dut.total%100);
        if (dut.np != 1 || dut.nn != 1 || dut.nd != 1 || dut.nq != 1 || dut.total != 41) begin
            $display("FAIL: counts mismatch"); errors = errors + 1;
        end
        grab_vga;
        $display("VGA frame written to vga_frame.ppm");
        press(2);
        #(5_000*10);
        #(20_000*10);
        if (dut.state != 8 || dut.spin != 0 || dut.pan != 90 || dut.tilt != 20 || !dut.u_pca.off_done) begin
            $display("FAIL: quit did not halt safely"); errors = errors + 1;
        end
        press(1);
        if (dut.total != 0) begin $display("FAIL: reset"); errors = errors + 1; end
        if (errors == 0) $display("PASS: all checks"); else $display("FAILED: %0d errors", errors);
        $finish;
    end

    // feeder PWM 量測 (應為 1540 us / 21540 us)
    real t_r, t_f, t_r2; reg measured = 0;
    always @(posedge feeder) begin
        if (!measured && t_f > 0 && t_r > 0) begin
            $display("[%0t] feeder PWM: high=%0.0f us period=%0.0f us (1 clk = 1 us)",
                     $time, (t_f - t_r)/10.0, ($realtime - t_r)/10.0);
            measured = 1;
        end
        t_r = $realtime;
    end
    always @(negedge feeder) t_f = $realtime;
    initial t_r = 0; initial t_f = 0;

    initial begin #(20_000_000*10); $display("TIMEOUT"); $finish; end
endmodule
