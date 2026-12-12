CC ?= gcc
CFLAGS ?= -O2 -std=c99 -Wall -Wextra -Wno-unused-parameter

all: sim_float sim_double

params.h: ../sim/params.py ../tools/gen_params.py
	python3 ../tools/gen_params.py

# float controller = what runs on the C2000 / Zynq ARM
sim_float: sim_main.c ems_ctrl.c plant_ref.c params.h
	$(CC) $(CFLAGS) -o $@ sim_main.c ems_ctrl.c plant_ref.c -lm

# double controller with full-length speed window = bit-for-bit port check vs Python
sim_double: sim_main.c ems_ctrl.c plant_ref.c params.h
	$(CC) $(CFLAGS) -DREAL_DOUBLE -DEMS_NW_MAX=1000 -o $@ sim_main.c ems_ctrl.c plant_ref.c -lm

clean:
	rm -f sim_float sim_double *.csv

.PHONY: all clean
