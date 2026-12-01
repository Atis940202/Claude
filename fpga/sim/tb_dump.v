// tb_dump.v - 驗證 vision_core 的 UART 特徵傾印 (sw_dump=1) 與 golden 直方圖一致
`timescale 1ns/1ps
module tb_dump;
    localparam W = 320, H = 240;
    reg pclk = 0; always #2 pclk = ~pclk;
    reg rst = 1;
    reg [15:0] frames [0:5*W*H-1];
    initial $readmemh("frames.mem", frames);
    reg vs = 1, hr = 0; reg [7:0] cd = 0; integer fx, fy;
    initial forever begin
        vs = 1; repeat (3*784) @(negedge pclk);
        vs = 0; repeat (17*784) @(negedge pclk);
        for (fy = 0; fy < H; fy = fy + 1) begin
            for (fx = 0; fx < W; fx = fx + 1) begin
                hr = 1; cd = frames[1*W*H + fy*W + fx][15:8]; @(negedge pclk);
                cd = frames[1*W*H + fy*W + fx][7:0]; @(negedge pclk);
            end
            hr = 0; repeat (144) @(negedge pclk);
        end
        repeat (10*784) @(negedge pclk);
    end
    wire tog, tx; wire [2:0] ty; wire [11:0] rq;
    vision_core #(.CROP_X0(40), .CROP_X1(280), .CROP_Y0(20), .CROP_Y1(220), .PCLK_HZ(1_000_000), .BAUD(250_000)) dut (
        .pclk(pclk), .rst(rst), .vsync(vs), .href(hr), .d(cd), .dump_en(1'b1), .dump_tag(8'd0),
        .res_toggle(tog), .res_type(ty), .res_rq4(rq), .dump_tx(tx));
    // UART 接收 (每 bit = 4 個 pclk)
    integer fd, nbytes = 0, k; reg [7:0] rb;
    initial begin
        fd = $fopen("dump.bin", "wb");
        #100 rst = 0;
        while (nbytes < 1029) begin
            @(negedge tx); repeat (2) @(posedge pclk);          // 起始位中點
            for (k = 0; k < 8; k = k + 1) begin repeat (4) @(posedge pclk); rb[k] = tx; end
            repeat (4) @(posedge pclk);
            $fwrite(fd, "%c", rb); nbytes = nbytes + 1;
        end
        $fclose(fd); $display("dump: %0d bytes, result type=%0d", nbytes, ty); $finish;
    end
endmodule
