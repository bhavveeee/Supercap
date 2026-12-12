/* See ems_ctrl.h. Line-by-line port of the controller section of sim/hess.py. */
#include "ems_ctrl.h"
#include "params.h"
#include <math.h>

#define R(x) ((real_t)(x))
static const real_t TC = R(P_Tc);
static const real_t RPM2RAD = R(3.14159265358979323846 / 30.0);
static const real_t SQRT3 = R(1.7320508075688772);

static real_t sat(real_t x, real_t lo, real_t hi) { return x < lo ? lo : (x > hi ? hi : x); }
static real_t sat_bl(real_t s, real_t phi)
{
    real_t r = s / phi;
    return r > R(1) ? R(1) : (r < R(-1) ? R(-1) : r);
}
static real_t rmax(real_t a, real_t b) { return a > b ? a : b; }
static real_t rmin(real_t a, real_t b) { return a < b ? a : b; }

void ems_ctrl_init(ctrl_state_t *s, int scheme, real_t Vpv0, real_t Ipv0,
                   real_t Ib0, real_t Db0, real_t Vuc0)
{
    int i;
    s->scheme = scheme;
    s->wref_ramp = 0;
    s->nw = (int)(P_Tw / P_Tc + 0.5);
    if (s->nw > EMS_NW_MAX) s->nw = EMS_NW_MAX;   /* window decimated below */
    for (i = 0; i < EMS_NW_MAX; i++) s->wbuf[i] = 0;
    s->wbi = 0; s->dec_cnt = 0;
    s->latch_t = -1; s->prev_mode_uc = 0; s->mode_uc = 0; s->mode_b = -1;
    s->accel_active = 0; s->uc_on = 0; s->uc_fade = 0;
    s->Vpv_ref = Vpv0; s->P_prev = 0; s->mppt_dir = 1; s->mppt_acc = 0;
    s->mppt_cnt = 0; s->n_mppt = (int)(P_T_mppt / P_Tc + 0.5);
    s->xi_pv = 0; s->Ipv_lp = Ipv0; s->Dpv = R(1) - Vpv0 / R(P_Vref);
    s->xi_v = 0; s->xi_i = 0; s->ib_ref = Ib0; s->ib_ref_prev = Ib0; s->Db = Db0;
    s->xi_uc = 0; s->xi_iu = 0; s->iuc_ref = 0; s->Duc = Vuc0 / R(P_Vref);
    s->xi_w = 0; s->xi_id = 0; s->xi_iq = 0; s->vd = 0; s->vq = 0; s->iq_ref = 0;
    s->id_m = 0; s->iq_m = 0;
    s->da = s->db = s->dc = R(0.5);
}

/* The speed-rate window holds Tw/Tc samples. With Tw = 50 ms and Tc = 50 us
 * that is 1000 samples, too many for small MCUs, so the buffer is filled at a
 * decimated rate: one sample every DEC controller steps, DEC*EMS_NW_MAX >= Tw/Tc. */
static int win_dec(void)
{
    int n = (int)(P_Tw / P_Tc + 0.5);
    int dec = (n + EMS_NW_MAX - 1) / EMS_NW_MAX;
    return dec < 1 ? 1 : dec;
}

void ems_ctrl_step(ctrl_state_t *s, const ctrl_in_t *in, ctrl_out_t *out)
{
    const real_t Vref = R(P_Vref), Dmin = R(P_Dmin), Dmax = R(P_Dmax);
    const real_t t = in->t, Vbus = in->Vbus;
    real_t m, ew, wref, we, ed, eq, vmax, vm, epv, Dff, u, Dpv_u, ev, ib_cmd, ds, ei;
    real_t i_inv, i_rest, c, sn, ia = in->ia, ib = in->ib, ic = -in->ia - in->ib;

    /* ---- speed reference: set-point + rate limiter ---- */
    if (in->w_set_rpm > s->wref_ramp)
        s->wref_ramp = rmin(in->w_set_rpm, s->wref_ramp + R(P_acc_rate) * TC);
    else if (in->w_set_rpm < s->wref_ramp)
        s->wref_ramp = rmax(in->w_set_rpm, s->wref_ramp - R(P_dec_rate) * TC);

    /* ---- EMS: battery mode, eq. 9 ---- */
    s->mode_b = in->G < R(P_Gth) ? R(1) : R(-1);

    /* ---- EMS: UC mode, eq. 10-11 ---- */
    {
        int dec = win_dec();
        int nwin = (int)(P_Tw / P_Tc + 0.5) / dec;     /* samples in window */
        real_t w_old = s->wbuf[s->wbi];
        real_t dw;
        if (nwin > EMS_NW_MAX) nwin = EMS_NW_MAX;
        if (++s->dec_cnt >= dec) {
            s->dec_cnt = 0;
            s->wbuf[s->wbi] = s->wref_ramp;
            s->wbi = (s->wbi + 1) % nwin;
        }
        dw = (s->wref_ramp - w_old) / R(P_Tw);
        if (dw > R(P_dw_th)) { m = 1; s->accel_active = 1; }
        else if (dw < -R(P_dw_th)) m = -1;
        else m = 0;
    }
    if (m == 0 && s->prev_mode_uc == -1 && s->latch_t < 0) s->latch_t = t;
    if (m == -1) s->latch_t = -1;
    if (s->latch_t >= 0) {
        if (t - s->latch_t <= R(P_Tlatch)) m = -1;
        else s->latch_t = -1;
    }
    if (m == 0 && s->accel_active && s->prev_mode_uc == 1) {
        if (in->w / RPM2RAD < R(P_w_tol) * s->wref_ramp) m = 1;
        else s->accel_active = 0;
    }
    if (m != 1 && s->latch_t < 0 && m != -1) s->accel_active = 0;
    if (m == 1 && s->prev_mode_uc == 0 && Vbus > R(1.02) * Vref) m = 0;
    s->mode_uc = m; s->prev_mode_uc = m;
    if (s->mode_uc != 0 && !s->uc_on) {
        s->uc_on = 1;
        s->Duc = sat(in->Vuc_t / Vbus, Dmin, Dmax);
    }
    if (s->mode_uc == 0 && s->uc_on && !s->uc_fade) s->uc_fade = 1;
    if (s->mode_uc != 0) s->uc_fade = 0;

    /* ---- FOC (identical in both schemes) ---- */
    c = (real_t)cos(in->theta_e); sn = (real_t)sin(in->theta_e);
    {
        real_t ial = ia, ibe = (ia + R(2) * ib) / SQRT3;
        s->id_m = ial * c + ibe * sn;
        s->iq_m = -ial * sn + ibe * c;
    }
    wref = s->wref_ramp * RPM2RAD;
    ew = wref - in->w;
    s->xi_w += ew * TC;
    s->iq_ref = R(P_kp_w) * ew + R(P_ki_w) * s->xi_w;
    if (s->iq_ref > R(P_iq_max)) { s->iq_ref = R(P_iq_max); s->xi_w -= ew * TC; }
    else if (s->iq_ref < -R(P_iq_max)) { s->iq_ref = -R(P_iq_max); s->xi_w -= ew * TC; }
    we = R(P_pp) * in->w;
    ed = -s->id_m; eq = s->iq_ref - s->iq_m;
    s->xi_id += ed * TC; s->xi_iq += eq * TC;
    s->vd = R(P_kp_id) * ed + R(P_ki_id) * s->xi_id - we * R(P_Ls) * s->iq_m;
    s->vq = R(P_kp_id) * eq + R(P_ki_id) * s->xi_iq + we * (R(P_Ls) * s->id_m + R(P_lam));
    vmax = Vbus / SQRT3;
    vm = (real_t)sqrt(s->vd * s->vd + s->vq * s->vq);
    if (vm > vmax) { s->vd *= vmax / vm; s->vq *= vmax / vm; }
    {   /* inverse Park/Clarke + min-max (SVPWM-equivalent) injection */
        real_t val = s->vd * c - s->vq * sn, vbe = s->vd * sn + s->vq * c;
        real_t va = val, vb = R(-0.5) * val + R(0.5) * SQRT3 * vbe;
        real_t vc = R(-0.5) * val - R(0.5) * SQRT3 * vbe;
        real_t v0 = -(rmax(va, rmax(vb, vc)) + rmin(va, rmin(vb, vc))) / R(2);
        s->da = sat(R(0.5) + (va + v0) / Vbus, 0, 1);
        s->db = sat(R(0.5) + (vb + v0) / Vbus, 0, 1);
        s->dc = sat(R(0.5) + (vc + v0) / Vbus, 0, 1);
    }

    /* ---- MPPT (P&O) + curtailment ---- */
    s->mppt_acc += in->Vpv * in->Ipv; s->mppt_cnt++;
    if (s->mppt_cnt >= s->n_mppt) {
        real_t Pm = s->mppt_acc / (real_t)s->mppt_cnt;
        if (Vbus > R(P_Vbus_curt)) s->Vpv_ref += R(4) * R(P_dV_mppt);
        else if (Pm < R(5)) { s->Vpv_ref -= R(4) * R(P_dV_mppt); s->mppt_dir = -1; }
        else {
            if (Pm <= s->P_prev) s->mppt_dir = -s->mppt_dir;
            s->Vpv_ref += s->mppt_dir * R(P_dV_mppt);
        }
        s->Vpv_ref = sat(s->Vpv_ref, R(100), R(0.98 * P_Ns_pv * P_Voc_mod));
        s->P_prev = Pm; s->mppt_acc = 0; s->mppt_cnt = 0;
    }

    /* ---- measured bus currents (all sensors available in HIL) ---- */
    i_inv = s->da * ia + s->db * ib + s->dc * ic;
    i_rest = (R(1) - s->Dpv) * in->Ipv + (s->uc_on ? s->Duc * in->Iuc : R(0))
             - i_inv - Vbus / R(P_Rload);

    /* ---- PV converter, eq. 12-15 ---- */
    epv = s->Vpv_ref - in->Vpv;
    s->xi_pv += epv * TC;
    Dff = R(1) - s->Vpv_ref / Vbus;
    if (s->scheme == SCHEME_NONLINEAR) {
        real_t spv = epv + R(P_lam_pv) * s->xi_pv;
        u = R(P_kp_pv) * epv + R(P_ki_pv) * s->xi_pv + R(P_ks_pv) * sat_bl(spv, R(P_phi_pv));
    } else {
        u = R(P_kp_pv_pi) * epv + R(P_ki_pv_pi) * s->xi_pv;
    }
    s->Ipv_lp += (in->Ipv - s->Ipv_lp) * TC / R(P_tau_damp);
    Dpv_u = Dff - u - R(P_Rd_pv) * (in->Ipv - s->Ipv_lp) / Vbus;
    s->Dpv = sat(Dpv_u, Dmin, Dmax);
    if (s->Dpv != Dpv_u) s->xi_pv -= epv * TC;

    /* ---- battery converter, eq. 16-20 ---- */
    ev = Vref - Vbus;
    s->xi_v += ev * TC;
    if (s->scheme == SCHEME_NONLINEAR) {
        real_t ibus_star = R(P_Cbus) * R(P_k1) * ev + R(P_kvi) * s->xi_v - i_rest;
        ib_cmd = ibus_star * Vbus / rmax(in->Vb_t, R(50));
    } else {
        ib_cmd = R(P_kp_vb_pi) * ev + R(P_ki_vb_pi) * s->xi_v;
    }
    ds = R(P_Ib_slew) * TC;
    s->ib_ref = sat(ib_cmd, s->ib_ref - ds, s->ib_ref + ds);
    s->ib_ref = sat(s->ib_ref, -R(P_Ib_max), R(P_Ib_max));
    if (s->ib_ref != ib_cmd && s->scheme == SCHEME_PI) s->xi_v -= ev * TC;
    ei = s->ib_ref - in->Ib;
    if (s->scheme == SCHEME_NONLINEAR) {
        real_t dib = (s->ib_ref - s->ib_ref_prev) / TC;
        real_t num = (in->Vb_t - R(P_Rb) * in->Ib) - R(P_Lb) * (dib + R(P_k2) * ei);
        real_t den = Vbus + R(P_Lb) * ev / R(P_Cbus);
        s->Db = sat(num / den, Dmin, Dmax);
    } else {
        real_t Db_u;
        s->xi_i += ei * TC;
        Db_u = in->Vb_t / Vbus - (R(P_kp_ib_pi) * ei + R(P_ki_ib_pi) * s->xi_i);
        s->Db = sat(Db_u, Dmin, Dmax);
        if (s->Db != Db_u) s->xi_i -= ei * TC;
    }
    s->ib_ref_prev = s->ib_ref;

    /* ---- UC converter (gated), eq. 21-23 ---- */
    if (s->uc_on) {
        real_t euc = Vref - Vbus, icmd, eiu;
        real_t Vuc_oc = in->Vuc_t + R(P_Resr) * in->Iuc;   /* open-circuit estimate */
        s->xi_uc += euc * TC;
        if (s->scheme == SCHEME_NONLINEAR) {
            real_t suc = euc + R(P_lam_uc) * s->xi_uc;
            icmd = R(P_kp_uc) * euc + R(P_ki_uc) * s->xi_uc + R(P_ks_uc) * sat_bl(suc, R(P_phi_uc));
        } else {
            icmd = R(P_kp_vu_pi) * euc + R(P_ki_vu_pi) * s->xi_uc;
        }
        if (s->mode_uc < 0 && Vuc_oc < R(P_Vuc_rated) * R(0.95))
            icmd -= R(P_kch_uc) * (R(P_Vuc_rated) * R(0.95) - Vuc_oc);
        if (s->uc_fade) {
            real_t r = R(P_Iuc_fade) * TC;
            s->iuc_ref = sat(0, s->iuc_ref - r, s->iuc_ref + r);
            s->xi_uc -= euc * TC;
            if (fabs(s->iuc_ref) < R(1e-9) && fabs(in->Iuc) < R(0.2)) {
                s->uc_on = 0; s->uc_fade = 0;
                s->xi_uc = 0; s->xi_iu = 0; s->iuc_ref = 0;
            }
        } else {
            if (s->mode_uc > 0) s->iuc_ref = sat(icmd, 0, R(P_Iuc_max));
            else if (R(P_latch_guard) > 0 && Vbus < R(0.98) * Vref)
                s->iuc_ref = sat(icmd, -R(P_Iuc_max), R(P_Iuc_max));
            else s->iuc_ref = sat(icmd, -R(P_Iuc_max), 0);
            if (s->iuc_ref != icmd) s->xi_uc -= euc * TC;
        }
        if (s->uc_on) {
            eiu = s->iuc_ref - in->Iuc;
            if (s->scheme == SCHEME_NONLINEAR) {
                s->Duc = sat((in->Vuc_t - R(P_Ruc) * in->Iuc - R(P_Luc) * R(P_k3) * eiu) / Vbus,
                             Dmin, Dmax);
            } else {
                real_t Du_u;
                s->xi_iu += eiu * TC;
                Du_u = in->Vuc_t / Vbus - (R(P_kp_iu_pi) * eiu + R(P_ki_iu_pi) * s->xi_iu);
                s->Duc = sat(Du_u, Dmin, Dmax);
                if (s->Duc != Du_u) s->xi_iu -= eiu * TC;
            }
        }
    }

    out->Dpv = s->Dpv; out->Db = s->Db; out->Duc = s->Duc; out->uc_en = (uint8_t)s->uc_on;
    out->da = s->da; out->db = s->db; out->dc = s->dc;
    out->mode_b = s->mode_b; out->mode_uc = s->mode_uc; out->Vpv_ref = s->Vpv_ref;
    out->ib_ref = s->ib_ref; out->iuc_ref = s->iuc_ref; out->iq_ref = s->iq_ref;
    out->Te_ref = R(1.5 * P_pp * P_lam) * s->iq_ref; out->wref_rpm = s->wref_ramp;
}
