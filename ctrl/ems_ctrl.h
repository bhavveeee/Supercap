/*
 * EMS + converter controllers + FOC for the PV-battery-UC e-cart.
 * Port of sim/hess.py. Plain C99, no dynamic memory, no libc beyond libm:
 * runs on a TI C2000 (F28379D), on the Zynq ARM core, or on a PC.
 *
 * Call ems_ctrl_step() once every P_Tc seconds (20 kHz) with fresh
 * measurements. Sign convention: Ib, Iuc > 0 = discharge into the bus.
 */
#ifndef EMS_CTRL_H
#define EMS_CTRL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif



#ifdef REAL_DOUBLE
typedef double real_t;
#else
typedef float real_t;
#endif

enum { SCHEME_PI = 0, SCHEME_NONLINEAR = 1 };

typedef struct {
    real_t t;          /* controller time (s), used by EMS timers and set-points */
    real_t Vbus;       /* DC-link voltage (V) */
    real_t Vpv, Ipv;   /* PV voltage, boost inductor current */
    real_t Vb_t, Ib;   /* battery terminal voltage, battery inductor current */
    real_t Vuc_t, Iuc; /* UC terminal voltage, UC inductor current */
    real_t ia, ib;     /* motor phase currents (ic = -ia-ib) */
    real_t theta_e;    /* electrical angle (rad) */
    real_t w;          /* mechanical speed (rad/s) */
    real_t G;          /* irradiance sensor (W/m^2) */
    real_t w_set_rpm;  /* drive-cycle speed set-point (r/min) */
} ctrl_in_t;

typedef struct {
    real_t Dpv, Db, Duc;      /* converter duties (0.2..0.8) */
    uint8_t uc_en;            /* UC converter gate enable */
    real_t da, db, dc;        /* inverter leg duties (0..1) */
    /* debug / logging */
    real_t mode_b, mode_uc, Vpv_ref, ib_ref, iuc_ref, iq_ref, Te_ref, wref_rpm;
} ctrl_out_t;

#ifndef EMS_NW_MAX
#define EMS_NW_MAX 64
#endif

typedef struct {
    int scheme;
    /* speed reference */
    real_t wref_ramp;
    /* EMS */
    real_t wbuf[EMS_NW_MAX]; int wbi, nw, dec_cnt;
    real_t latch_t, prev_mode_uc, mode_uc, mode_b;
    int accel_active, uc_on, uc_fade;
    /* MPPT */
    real_t Vpv_ref, P_prev, mppt_dir, mppt_acc; int mppt_cnt, n_mppt;
    /* PV */
    real_t xi_pv, Ipv_lp, Dpv;
    /* battery */
    real_t xi_v, xi_i, ib_ref, ib_ref_prev, Db;
    /* UC */
    real_t xi_uc, xi_iu, iuc_ref, Duc;
    /* FOC */
    real_t xi_w, xi_id, xi_iq, vd, vq, iq_ref, id_m, iq_m;
    real_t da, db, dc;
} ctrl_state_t;

/* Initialise. Ipv0/Ib0 let the controller start from the plant's steady state. */
void ems_ctrl_init(ctrl_state_t *s, int scheme, real_t Vpv0, real_t Ipv0,
                   real_t Ib0, real_t Db0, real_t Vuc0);
void ems_ctrl_step(ctrl_state_t *s, const ctrl_in_t *in, ctrl_out_t *out);

#ifdef __cplusplus
}
#endif

#endif
