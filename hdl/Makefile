# Run everything from hdl/:  make sim   (Verilator closed-loop co-simulation)
#                            make lint  (Verilator lint)
#                            make synth (Yosys synthesis for Xilinx 7-series)
CTRL = ../ctrl
VFLAGS = -Wall -Wno-UNUSEDSIGNAL -Wno-WIDTHTRUNC -Wno-WIDTHEXPAND -Wno-DECLFILENAME

gen/plant_coeffs.vh: ../sim/params.py ../tools/gen_hdl.py
	python3 ../tools/gen_hdl.py

$(CTRL)/params.h: ../sim/params.py ../tools/gen_params.py
	python3 ../tools/gen_params.py

lint: gen/plant_coeffs.vh
	verilator --lint-only $(VFLAGS) -I. hil_plant.v

obj_dir/Vhil_plant: hil_plant.v tb/hil_tb.cpp gen/plant_coeffs.vh $(CTRL)/params.h $(CTRL)/ems_ctrl.c
	verilator --cc --exe --build -O3 $(VFLAGS) -I. --top-module hil_plant \
	  -CFLAGS "-O2 -I$(abspath $(CTRL)) -DREAL_DOUBLE -DEMS_NW_MAX=1000" \
	  hil_plant.v tb/hil_tb.cpp $(abspath $(CTRL))/ems_ctrl.c -o Vhil_plant

sim: obj_dir/Vhil_plant
	obj_dir/Vhil_plant 1 hil_nonlinear.csv
	obj_dir/Vhil_plant 0 hil_pi.csv

synth: gen/plant_coeffs.vh
	yosys -q -l synth.log -p "read_verilog -I. hil_plant.v; synth_xilinx -top hil_plant -family xc7; stat" \
	  && grep -A40 "Number of cells" synth.log | head -60

clean:
	rm -rf obj_dir *.csv synth.log

.PHONY: lint sim synth clean
