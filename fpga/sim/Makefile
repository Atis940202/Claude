# 需要 Icarus Verilog:  make  (於 fpga/sim 目錄)
RTL = ../rtl/util.v ../rtl/servo.v ../rtl/i2c.v ../rtl/vision.v ../rtl/sorter_ctrl.v ../rtl/vga_ui.v ../rtl/coin_sorter_top.v
all: run
mem:
	cp ../mem/w1.mem ../mem/b1.mem ../mem/w2.mem ../mem/b2.mem ../mem/font8x16.mem .
frames.mem: ../mem/w1.mem
	python3 ../tools/make_tb_frames.py ../mem .
tb: $(RTL) tb_coin_sorter.v mem frames.mem
	iverilog -g2005 -DSIM -o tb.vvp tb_coin_sorter.v $(RTL)
run: tb
	vvp -n tb.vvp | tee sim.log
	python3 ../tools/check_sim.py sim.log golden.txt
clean:
	rm -f tb.vvp sim.log vga_frame.ppm *.mem golden.txt
