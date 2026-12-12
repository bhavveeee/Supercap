#include "plant_ref.h"
#include "params.h"
#include <math.h>

#define TWO_PI_3 2.0943951023931953

double pv_array_current(double V, double G)
{
    const double Voc = P_Voc_mod, Isc = P_Isc_mod, Vmp = P_Vmp_mod, Imp = P_Imp_mod;
    const double C2 = (Vmp / Voc - 1.0) / log(1.0 - Imp / Isc);
    const double C1 = (1.0 - Imp / Isc) * exp(-Vmp / (C2 * Voc));
    double Vm = V / P_Ns_pv;
    double Im = Isc * G / 1000.0 - Isc * C1 * (exp(Vm / (C2 * Voc)) - 1.0);
    if (Im < 0) Im = 0;
    return Im * P_Np_pv;
}

void plant_init(plant_t *x, double G0, double *Db0)
{
    double OCV0;
    x->Vbus = P_Vref; x->Vpv = 145.0; x->Ipv = pv_array_current(x->Vpv, G0);
    x->SoCb = P_SoCb0; x->Vuc = P_Vuc0; x->Iuc = 0;
    x->id = x->iq = x->w = x->th = 0;
    OCV0 = P_Vb0 + P_Vb1 * x->SoCb;
    x->Ib = -(x->Vpv * x->Ipv - P_Vref * P_Vref / P_Rload) / OCV0;
    if (x->Ib < -P_Ib_max) x->Ib = -P_Ib_max;
    if (x->Ib > P_Ib_max) x->Ib = P_Ib_max;
    x->V1b = x->Ib * P_R1b;
    *Db0 = (OCV0 - x->V1b - (P_R0b + P_Rb) * x->Ib) / P_Vref;
}

static void park_v(const plant_t *x, const plant_in_t *u, double *vd, double *vq)
{
    double va = u->da * x->Vbus, vb = u->db * x->Vbus, vc = u->dc * x->Vbus;
    double vn = (va + vb + vc) / 3.0;
    double al, be, c = cos(x->th), s = sin(x->th);
    va -= vn; vb -= vn; vc -= vn;
    al = (2.0 / 3.0) * (va - 0.5 * vb - 0.5 * vc);
    be = (vb - vc) / sqrt(3.0);
    *vd = al * c + be * s;
    *vq = -al * s + be * c;
}

void plant_step(plant_t *x, const plant_in_t *u, double dt)
{
    const double pp = P_pp, Ls = P_Ls, lam = P_lam;
    double vd, vq, Ipv_src, dIpv, dVpv, OCV, Vb_term, dIb, dV1, dIuc = 0, did, diq;
    double Te, dw, ia, ib, ic, i_inv, i_bus, we, c, s;

    park_v(x, u, &vd, &vq);
    Ipv_src = pv_array_current(x->Vpv, u->G);
    dIpv = (x->Vpv - P_Rpv * x->Ipv - (1.0 - u->Dpv) * x->Vbus) / P_Lpv;
    dVpv = (Ipv_src - x->Ipv) / P_Cpv;
    OCV = P_Vb0 + P_Vb1 * x->SoCb;
    Vb_term = OCV - x->V1b - P_R0b * x->Ib;
    dIb = (Vb_term - P_Rb * x->Ib - u->Db * x->Vbus) / P_Lb;
    dV1 = (x->Ib - x->V1b / P_R1b) / P_C1b;
    if (u->uc_en)
        dIuc = (x->Vuc - (P_Resr + P_Ruc) * x->Iuc - u->Duc * x->Vbus) / P_Luc;
    we = pp * x->w;
    did = (vd - P_Rs * x->id + we * Ls * x->iq) / Ls;
    diq = (vq - P_Rs * x->iq - we * Ls * x->id - we * lam) / Ls;
    Te = 1.5 * pp * lam * x->iq;
    dw = (Te - u->TL * (x->w > 1.0 ? 1.0 : x->w) - P_Bf * x->w) / P_J;
    c = cos(x->th); s = sin(x->th);
    ia = x->id * c - x->iq * s;
    ib = x->id * cos(x->th - TWO_PI_3) - x->iq * sin(x->th - TWO_PI_3);
    ic = -ia - ib;
    i_inv = u->da * ia + u->db * ib + u->dc * ic;
    i_bus = (1.0 - u->Dpv) * x->Ipv + u->Db * x->Ib + (u->uc_en ? u->Duc * x->Iuc : 0.0)
            - i_inv - x->Vbus / P_Rload;

    x->Ipv += dIpv * dt; if (x->Ipv < 0) x->Ipv = 0;
    x->Vpv += dVpv * dt;
    x->Ib += dIb * dt;
    x->V1b += dV1 * dt;
    x->SoCb -= x->Ib * dt / P_Qb;
    if (u->uc_en) x->Iuc += dIuc * dt; else x->Iuc = 0;
    x->Vuc -= x->Iuc * dt / P_Cuc;
    x->id += did * dt; x->iq += diq * dt;
    x->w += dw * dt;
    x->th += pp * x->w * dt;
    if (x->th > 6.283185307179586) x->th -= 6.283185307179586;
    x->Vbus += i_bus / P_Cbus * dt;
}

void plant_measure(const plant_t *x, plant_meas_t *m)
{
    double c = cos(x->th), s = sin(x->th);
    m->Vbus = x->Vbus; m->Vpv = x->Vpv; m->Ipv = x->Ipv;
    m->Ib = x->Ib; m->Vb_t = P_Vb0 + P_Vb1 * x->SoCb - x->V1b - P_R0b * x->Ib;
    m->Iuc = x->Iuc; m->Vuc_t = x->Vuc - P_Resr * x->Iuc;
    m->ia = x->id * c - x->iq * s;
    m->ib = x->id * cos(x->th - TWO_PI_3) - x->iq * sin(x->th - TWO_PI_3);
    m->ic = -m->ia - m->ib;
    m->theta_e = x->th; m->w = x->w; m->Te = 1.5 * P_pp * P_lam * x->iq;
}
