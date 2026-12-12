# Supercap: FPGA HIL validation of a battery–supercapacitor EMS

Study Oriented Project (SOP), Sem II 2026-27, under Prof. Dheerendra Singh (EEE, BITS Pilani).

## The task

Implement the controller from the paper below on an FPGA board in **Hardware-in-the-Loop (HIL)** mode. The hardware-validated version will go to an **IEEE Transactions** journal.

> T. V. S. Srikala, R. R. Singh, D. Singh, "Energy Management for a Solar-Assisted E-Cart PMSM Drive Using Battery-Supercapacitor Hybrid Storage," IEEE DELCON 2026, BITS Pilani, Nov 19-21, 2026.

The paper's own "future work" line asks for HIL validation, so this project closes that gap.

## What the paper models (MATLAB/Simulink)

A PV array, a Li-ion battery and an ultracapacitor (UC) share a **300 V DC bus** that feeds a two-level inverter and a **FOC surface PMSM** (6 N·m, 4500 r/min) on an e-cart.

| Converter | Controller | Role |
|---|---|---|
| PV boost | SMC duty loop tracking the MPPT voltage reference | Extracts solar power |
| Battery bidirectional | Backstepping (Lyapunov) on voltage and current error | Holds the 300 V bus, carries average power |
| UC bidirectional | SMC, **speed-gated** | Active only while the speed reference changes |
| All three (baseline) | PI | Comparison case |

**EMS logic**
- Battery mode: +1 (discharge) if irradiance G < G_th, −1 (charge) otherwise. No standby mode.
- UC mode: +1 if dω_ref/dt > Δth, −1 if < −Δth, 0 otherwise. A charge latch holds −1 for T_latch after braking.
- Speed transition counts as done when ω ≥ 0.993 ω_ref.

**Key parameters**
- C_bus = 4500 µF; fixed-step solver at 5 µs
- Duty clamp 0.2–0.8 on all converters
- I_batt,ref clamp ±15 A; I_uc,ref clamp ±10 A
- PV: 5 series × 2 parallel modules, 426.3 W each (Vmp 29 V, Imp 14.7 A)
- Test: 25 s multi-step speed profile (0.5–3 krpm, nine steps) with varying irradiance

**Simulation results to reproduce on hardware**

| Metric | PI | SMC/BS/SMC |
|---|---|---|
| Steady-state band | 300–322 V | 297–300 V |
| Peak transient | ≈342 V | ≈320 V |
| Overshoot | ≈14% | ≈6.7% |
| Settling (±2%) | not reached | ≈1.3 s |
| Time inside ±2% band | ≈20% | ≈85% |

## Open questions for Prof. Singh

1. Which FPGA board and HIL platform (e.g. OPAL-RT, Typhoon HIL, or a Xilinx/Intel dev board running the plant model)?
2. Is the plant (converters + PMSM) emulated on the FPGA with the controller on a separate board, or both on the FPGA?
3. Can we get the original Simulink model and the values not given in the paper (L_PV, L_batt, L_uc, R values, SMC/backstepping gains, G_th, Δth, T_latch, battery and UC ratings)?
4. Fixed-point word lengths and the target control-loop rate.

## Proposed plan

1. Rebuild the Simulink model and match the paper's Table V numbers.
2. Discretise the controllers and EMS and convert them to fixed point.
3. Generate HDL (HDL Coder or hand-written Verilog/VHDL) and check it against the floating-point model.
4. Run HIL on the board, with the plant emulated in real time.
5. Compare HIL results with simulation for PI and SMC/BS/SMC, and write up the work for the Transactions paper.

## Repo layout

```
docs/STATUS.md   what is built, how it was verified, deviations, open issues (read first)
sim/             Python reference model (params.py = every parameter, PAPER/ASSUMED)
ctrl/            controller in C (portable to C2000 / Zynq ARM) + float plant reference
hdl/             fixed-point real-time plant in Verilog, Verilator co-sim, Yosys synth
tools/           generators (params.h, Verilog constants, LUTs) and log comparison
results/         figures and Table V metrics from the reference model
```
