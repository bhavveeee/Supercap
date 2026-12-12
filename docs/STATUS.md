# Project status

Last updated: 12 Dec 2026.

The goal is FPGA hardware-in-the-loop (HIL) validation of the DELCON 2026 paper's energy-management scheme. This file records what is built, how each part was checked, where the model differs from the paper, and what is still open. Read it before trusting any number in `results/`.

## 1. What exists

| Part | Files | What it is |
|---|---|---|
| Parameters | `sim/params.py` | One source for every value. Each is tagged PAPER or ASSUMED. C and Verilog constants are generated from it. |
| Reference model | `sim/hess.py`, `sim/run_paper_profile.py` | Averaged Python model of the full system (PV boost, battery and UC converters, 300 V bus, FOC PMSM, EMS), with both the PI and SMC/backstepping/SMC schemes. Produces equivalents of the paper's Figs. 2-5 and Table V in `results/`. |
| Controller in C | `ctrl/ems_ctrl.c/.h` | Port of the EMS, the converter controllers and the FOC to plain C99. Runs in float on a TI C2000 or the Zynq ARM core, and in double for verification. |
| Float plant in C | `ctrl/plant_ref.c/.h`, `ctrl/sim_main.c` | Same plant in C, with a three-leg inverter driven by duties as real hardware would be. Golden reference for the Verilog. |
| FPGA plant | `hdl/hil_plant.v` | Fixed-point real-time plant. One 5 us step takes 7 clock cycles. |
| Generators | `tools/gen_params.py`, `tools/gen_hdl.py` | Write `ctrl/params.h`, `hdl/gen/plant_coeffs.vh`, and the PV and sine lookup tables. |
| Co-simulation | `hdl/tb/hil_tb.cpp`, `hdl/Makefile` | Verilator runs the Verilog plant in closed loop with the C controller, the same split as on a Zynq board (plant in fabric, controller on ARM). |

## 2. Verification done (all runs are the full 25 s profile)

| Check | Result | Verdict |
|---|---|---|
| PV model against the paper's module ratings | MPP at 4263.0 W, 145.00 V, 29.400 A (paper array: 4263 W, 145 V, 29.4 A) | Pass |
| Solver step: 5 us against 1 us | Vbus max diff 0.08 V; Ib 0.006 A; speed 0.008 r/min. Iuc differs at a few UC switching instants (RMS 0.17 A) | Pass. 5 us (the paper's step) is accurate. |
| C controller (double) against Python, PI | Vbus max 0.24 V, RMS 0.012 V | Pass |
| C controller (double) against Python, nonlinear | Vbus max 1.3 V, RMS 0.06 V. Battery/UC split differs by up to 1.5 A while their combined bus current agrees (see 4.1) | Pass, with the caveat in 4.1 |
| Verilog fixed-point plant against C double plant, PI | Vbus max 0.84 V, RMS 0.05 V; Ib RMS 0.014 A | Pass |
| Verilog fixed-point plant against C double plant, nonlinear | Vbus max 0.18 V, RMS 0.009 V. Iuc differs by up to 5.7 A for 71 ms around t = 19.7 s at a threshold decision (see 4.2) | Pass, with the caveat in 4.2 |
| Verilator lint (`-Wall`) | Clean | Pass |
| Yosys synthesis, Xilinx 7-series | 192 DSP48E1, about 6.0k LUTs, 2.1k FFs, 1.3k CARRY4 | Fits a Zynq-7020 (PYNQ-Z2), but uses 87 % of its DSPs |

Not yet checked:
- **Timing:** there's no place-and-route here. Vivado must confirm 100 MHz.
- **Behaviour on real hardware.**
- **Parameter sensitivity**, beyond the one case in `results/fig_sensitivity_latch.png`.

## 3. Where this model differs from the paper, and why

Each of these needs Prof. Singh's confirmation or the original Simulink model.

1. **Values the paper doesn't give are assumed.** These include all inductances and resistances, the controller gains, the battery and UC ratings, G_th, the speed-rate threshold, T_latch, the motor's pole pairs, Rs, Ls, flux and J, and the exact speed and irradiance profiles. They are marked ASSUMED in `sim/params.py`. **The results therefore show that this model works. They do not yet reproduce the paper's figures.**
2. **Backstepping law.** The paper gives only the Lyapunov function (eq. 19) and its target derivative (eq. 20). The duty law used here is derived from them in `sim/hess.py`, with a bus-current feed-forward in the first step.
3. **Eq. 21.** The paper writes the UC error as Vuc,ref - Vbus. Here it is taken as the bus-voltage error Vref - Vbus.
4. **UC controller structure.** The paper's eq. 23 sets the duty directly. Here the SMC law sets a UC current reference, and an inner current loop follows it. A direct duty law cannot enforce the ±10 A clamp or the mode-dependent current direction.
5. **PV active damping.** This is not in the paper. Without it, the duty-only PV voltage loop (eq. 15) oscillates at about 250 Hz whenever the panel works below its maximum-power voltage, where it behaves like a current source. It is applied identically in both schemes.
6. **PV curtailment** above 312 V. This is not in the paper. Without it, the bus overcharges when PV surplus plus braking energy exceeds what the storage can absorb.
7. **UC hand-over ramp.** This is not in the paper. When the UC is gated off, its current ramps to zero at 30 A/s instead of stepping. Without it, every gate-off caused a 20-40 V bus spike.
8. **Latch guard.** This is not in the paper, and can be switched off with `latch_guard = 0`. During the post-braking charge latch, the UC may also discharge if the bus sags below 294 V. With the paper's logic as written, the bus falls to 260 V when the motor draws power again right after braking, because the latched UC is only allowed to charge.
9. **PI baseline.** The PI loops here have integral action and anti-windup, so they show no steady offset. The paper's PI holds a +14-18 V offset (+5 %, +7.3 % and +14 V are quoted in different places), which suggests a different PI implementation. Ask how it was built.

## 4. Open issues found by these checks

1. **The battery and UC loops fight.** In the nonlinear scheme, both the battery loop (kvi) and the UC loop (ki_uc) integrate the same bus error. While the UC is on, how the current splits between them has no unique answer and drifts. Two runs whose totals agree to 0.001 A can split 1.4 A differently. Possible fixes: no integral on the UC (P plus SMC term only), or freeze the battery integral while the UC is on. Discuss with Prof. Singh.
2. **Threshold decisions are fragile.** The EMS makes hard on/off decisions at fixed thresholds (the bus entry check, the latch guard at 294 V). A few tenths of a volt of difference, such as fixed-point rounding, can change when the UC switches, which moves its current by several amps for tens of milliseconds. Adding hysteresis would make the results reproducible on hardware.
3. **DSP use.** 192 of the 220 DSPs on a Zynq-7020. Sharing multipliers between pipeline stages would bring this well down, since the step finishes in 7 of the 500 available cycles.
4. **Sensor lag.** Ia, ib, ic, Vb_t, Vuc_t and Te from the FPGA plant lag the state outputs by one 5 us step. This is negligible at a 50 us control period, but note it in the paper.
5. **Averaged model.** No switching ripple, dead-time or converter losses. True for the paper's model as well. A switching-level model is a possible later step.

## 5. How to reproduce

```bash
pip install numpy scipy matplotlib numba
python3 sim/run_paper_profile.py          # figures + results/table_v_metrics.md
python3 tools/gen_params.py && python3 tools/gen_hdl.py
make -C ctrl                              # C controller + float plant
make -C hdl sim                           # Verilator co-simulation (needs verilator)
make -C hdl synth                         # Yosys synthesis report (needs yosys)
python3 tools/compare_sil.py <reference log> <test log>
```

## 6. Needs Prof. Singh or the lab

- The original Simulink model (.slx), to replace every ASSUMED value and confirm points 2-4 and 9 in section 3.
- The board and HIL setup: plant on the FPGA with a separate controller board, or both on one Zynq.
- Vivado, for place-and-route, timing, and the AXI/DAC wrapper around `hil_plant.v`.
- Decisions on the open issues in section 4.
