"""System parameters for the PV-battery-UC e-cart model.

Every value is tagged:
  PAPER   - taken directly from the DELCON 2026 paper (Tables I, II, text)
  ASSUMED - not given in the paper; chosen to be physically consistent.
            Replace these with the values from the original Simulink model.
"""
import numpy as np

P = {
    # ---- simulation ----------------------------------------------------
    "dt":        5e-6,      # PAPER: fixed-step 5 us solver
    "Tc":        50e-6,     # ASSUMED: controller sample time (20 kHz PWM)
    "Tend":      25.0,      # PAPER: 25 s test

    # ---- DC bus ----------------------------------------------------------
    "Vref":      300.0,     # PAPER
    "Cbus":      4500e-6,   # PAPER
    "Rload":     10e3,      # ASSUMED: bleeder resistor (eq. 2 R_load)

    # ---- PV array (5s x 2p) ---------------------------------------------
    "Ns_pv":     5.0,       # PAPER
    "Np_pv":     2.0,       # PAPER
    "Vmp_mod":   29.0,      # PAPER
    "Imp_mod":   14.7,      # PAPER
    # Voc is DERIVED (below) so that the model's true maximum-power point sits
    # exactly at the paper's Vmp/Imp for the assumed Isc.
    "Voc_mod":   None,
    "Isc_mod":   15.6,      # ASSUMED
    "Cpv":       470e-6,    # ASSUMED: PV-side input capacitor
    "Lpv":       2e-3,      # ASSUMED
    "Rpv":       0.05,      # ASSUMED: R_PV in eq. 1
    "Rd_pv":     6.0,       # ASSUMED: active-damping virtual resistance (ohm)
    "tau_damp":  5e-3,      # ASSUMED: high-pass time constant for damping

    # ---- battery (Thevenin: OCV(SoC) - R0 - R1||C1) ----------------------
    "Vb0":       180.0,     # ASSUMED: OCV = Vb0 + Vb1*SoC  -> ~208 V at 70 %
    "Vb1":       40.0,      # ASSUMED
    "Qb":        40.0*3600, # ASSUMED: 40 Ah
    "R0b":       0.08,      # ASSUMED
    "R1b":       0.04,      # ASSUMED
    "C1b":       2500.0,    # ASSUMED (tau = 100 s RC lag)
    "SoCb0":     0.70,      # ASSUMED
    "Lb":        2e-3,      # ASSUMED
    "Rb":        0.05,      # ASSUMED: R_batt in eq. 3
    "Ib_max":    15.0,      # PAPER: I_batt,ref clamp
    "Ib_slew":   60.0,      # ASSUMED: slew limit on battery reference (A/s)

    # ---- ultracapacitor --------------------------------------------------
    "Cuc":       6.0,       # ASSUMED: 6 F, 160 V module
    "Vuc_rated": 160.0,     # ASSUMED
    "Vuc0":      140.0,     # ASSUMED initial voltage
    "Resr":      0.02,      # ASSUMED
    "Luc":       1e-3,      # ASSUMED
    "Ruc":       0.05,      # ASSUMED: R_uc in eq. 4
    "Iuc_max":   10.0,      # PAPER: I_uc,ref clamp
    "Iuc_fade":  30.0,      # ASSUMED: UC hand-over ramp when gated off (A/s)

    # ---- PMSM (surface, 6 N.m, 300 V, 4500 r/min) -------------------------
    "pp":        4.0,       # ASSUMED pole pairs
    "Rs":        0.4,       # ASSUMED
    "Ls":        2.5e-3,    # ASSUMED (Ld = Lq)
    "lam":       0.1,       # ASSUMED flux linkage -> Kt = 0.6 N.m/A
    "J":         0.05,      # ASSUMED (includes reflected cart inertia)
    "Bf":        0.0003,    # ASSUMED
    "TL":        5.0,       # PAPER: 5 N.m torque during steady speed
    "iq_max":    15.0,      # ASSUMED

    # ---- duty clamp --------------------------------------------------------
    "Dmin":      0.2,       # PAPER
    "Dmax":      0.8,       # PAPER

    # ---- EMS -----------------------------------------------------------------
    "Gth":       500.0,     # ASSUMED irradiance threshold (W/m^2)
    "Tw":        0.05,      # ASSUMED speed-rate window (s)
    "dw_th":     100.0,     # ASSUMED speed-rate threshold (r/min/s)
    "Tlatch":    1.0,       # ASSUMED charge-latch time (s)
    "latch_guard": 1.0,     # NOT IN PAPER: 1 = UC may support a sagging bus
                            # during the charge latch (0 = paper as written)
    "w_tol":     0.993,     # PAPER: speed transition done at w >= 0.993 w_ref
    "acc_rate":  500.0,     # ASSUMED speed-reference ramp, accel (r/min/s)
    "dec_rate":  1500.0,    # ASSUMED speed-reference ramp, braking (r/min/s)

    # ---- MPPT (P&O) ----------------------------------------------------------
    "T_mppt":    0.01,      # ASSUMED
    "dV_mppt":   0.5,       # ASSUMED
    "Vbus_curt": 312.0,     # ASSUMED: PV curtailment threshold (not in paper)

    # ---- FOC (identical in both schemes) -------------------------------------
    "kp_id":     5.0,  "ki_id": 800.0,
    "kp_w":      1.5,  "ki_w":  15.0,

    # ---- nonlinear scheme gains (ASSUMED) ------------------------------------
    # PV SMC, eq. 13-15
    "kp_pv": 0.004, "ki_pv": 0.4, "ks_pv": 0.01, "lam_pv": 50.0, "phi_pv": 2.0,
    # battery backstepping, eq. 16-20
    "k1": 150.0, "kvi": 2.0, "k2": 2000.0,
    # UC SMC, eq. 21-23 (outer) + current inner loop
    "kp_uc": 1.5, "ki_uc": 60.0, "ks_uc": 4.0, "lam_uc": 40.0, "phi_uc": 3.0,
    "k3": 3000.0, "kch_uc": 0.5,

    # ---- PI baseline gains (ASSUMED) -----------------------------------------
    "kp_pv_pi": 0.004, "ki_pv_pi": 0.4,
    "kp_vb_pi": 1.35,  "ki_vb_pi": 60.0,
    "kp_ib_pi": 0.004, "ki_ib_pi": 4.0,
    "kp_vu_pi": 1.5,   "ki_vu_pi": 60.0,
    "kp_iu_pi": 0.003, "ki_iu_pi": 3.0,
}

# Explicit PV model I = Isc[1 - C1(exp(V/(C2 Voc)) - 1)] passes through
# (Vmp, Imp) by construction; requiring dP/dV = 0 there gives
#   Voc = Vmp - ln(1 - Imp/Isc) * Vmp * (Isc - Imp) / Imp
P["Voc_mod"] = P["Vmp_mod"] - np.log(1.0 - P["Imp_mod"] / P["Isc_mod"]) \
    * P["Vmp_mod"] * (P["Isc_mod"] - P["Imp_mod"]) / P["Imp_mod"]

NAMES = list(P.keys())
IDX = {k: i for i, k in enumerate(NAMES)}


def as_array(p=None):
    p = dict(P if p is None else p)
    return np.array([p[k] for k in NAMES], dtype=np.float64)


# Test profiles ---------------------------------------------------------------
# Nine speed steps between 0.5 and 3 krpm (PAPER: "nine steps, 0.5-3 krpm").
# Exact step times/levels are ASSUMED.
SPEED_T = np.array([0.5, 3.0, 5.5, 8.0, 10.0, 12.5, 15.5, 19.0, 22.0])
SPEED_R = np.array([500., 1000., 1500., 2000., 1500., 2500., 3000., 2000., 1000.])

# Irradiance: two crossings each way of G_th -> battery changes mode 3 times
# (PAPER: "the battery changed mode only three times"). Levels ASSUMED.
IRR_T = np.array([0.0, 7.0, 8.0, 14.0, 15.0, 20.0, 21.0, 25.0])
IRR_G = np.array([700., 700., 300., 300., 650., 650., 400., 400.])
