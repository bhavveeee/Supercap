/* Closed-loop software-in-the-loop run: float plant (plant_ref.c) + the C
 * controller (ems_ctrl.c). Writes a CSV log every 1 ms.
 * Usage: sim_main <scheme 0|1> <out.csv> */
#include <stdio.h>
#include <stdlib.h>
#include "ems_ctrl.h"
#include "params.h"
#include "plant_ref.h"

static double interp_lin(double t, const double *T, const double *V, int n)
{
    int k;
    if (t <= T[0]) return V[0];
    for (k = 0; k < n - 1; k++)
        if (t < T[k + 1]) return V[k] + (t - T[k]) / (T[k + 1] - T[k]) * (V[k + 1] - V[k]);
    return V[n - 1];
}
static double interp_step(double t, const double *T, const double *R, int n)
{
    double r = 0; int k;
    for (k = 0; k < n; k++) if (t >= T[k]) r = R[k];
    return r;
}

int main(int argc, char **argv)
{
    int scheme = argc > 1 ? atoi(argv[1]) : 1;
    const char *fn = argc > 2 ? argv[2] : "sil.csv";
    long n = (long)(P_Tend / P_dt + 0.5), nc = (long)(P_Tc / P_dt + 0.5), k;
    long nlog = (long)(1e-3 / P_dt + 0.5);
    plant_t x; plant_in_t u; plant_meas_t m;
    ctrl_state_t cs; ctrl_in_t ci; ctrl_out_t co = {0};
    double Db0;
    FILE *f = fopen(fn, "w");
    if (!f) { perror(fn); return 1; }

    plant_init(&x, interp_lin(0, IRR_T, IRR_G, N_IRR), &Db0);
    ems_ctrl_init(&cs, scheme, (real_t)x.Vpv, (real_t)x.Ipv, (real_t)x.Ib, (real_t)Db0,
                  (real_t)x.Vuc);
    u.Dpv = 1.0 - x.Vpv / P_Vref; u.Db = Db0; u.Duc = x.Vuc / P_Vref; u.uc_en = 0;
    u.da = u.db = u.dc = 0.5; u.TL = P_TL;

    fprintf(f, "t,Vbus,Vpv,Ipv,Ib,Iuc,Vuc,w_rpm,wref_rpm,Te,mode_b,mode_uc,Dpv,Db,Duc\n");
    for (k = 0; k < n; k++) {
        double t = k * P_dt;
        u.G = interp_lin(t, IRR_T, IRR_G, N_IRR);
        if (k % nc == 0) {
            plant_measure(&x, &m);
            ci.t = (real_t)t; ci.Vbus = (real_t)m.Vbus; ci.Vpv = (real_t)m.Vpv;
            ci.Ipv = (real_t)m.Ipv; ci.Vb_t = (real_t)m.Vb_t; ci.Ib = (real_t)m.Ib;
            ci.Vuc_t = (real_t)m.Vuc_t; ci.Iuc = (real_t)m.Iuc; ci.ia = (real_t)m.ia;
            ci.ib = (real_t)m.ib; ci.theta_e = (real_t)m.theta_e; ci.w = (real_t)m.w;
            ci.G = (real_t)u.G;
            ci.w_set_rpm = (real_t)interp_step(t, SPEED_T, SPEED_R, N_SPEED);
            ems_ctrl_step(&cs, &ci, &co);
            u.Dpv = co.Dpv; u.Db = co.Db; u.Duc = co.Duc; u.uc_en = co.uc_en;
            u.da = co.da; u.db = co.db; u.dc = co.dc;
        }
        if (k % nlog == 0) {
            plant_measure(&x, &m);
            fprintf(f, "%.6f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.4f,%g,%g,%.5f,%.5f,%.5f\n",
                    t, x.Vbus, x.Vpv, x.Ipv, x.Ib, x.Iuc, x.Vuc, x.w * 30.0 / 3.14159265358979,
                    (double)co.wref_rpm, m.Te, (double)co.mode_b, (double)co.mode_uc,
                    u.Dpv, u.Db, u.Duc);
        }
        plant_step(&x, &u, P_dt);
    }
    fclose(f);
    return 0;
}
