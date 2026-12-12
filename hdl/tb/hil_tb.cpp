// Closed-loop co-simulation: Verilated hil_plant.v + C controller (ems_ctrl.c).
// This is the same pairing as on a Zynq board (plant in PL, controller on PS),
// minus the AXI bus. Usage (run from hdl/):  obj_dir/Vhil_plant <scheme> <out.csv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include "Vhil_plant.h"
#include "verilated.h"
extern "C" {
#include "ems_ctrl.h"
#include "params.h"
}

static double interp_lin(double t, const double *T, const double *V, int n) {
    if (t <= T[0]) return V[0];
    for (int k = 0; k < n - 1; k++)
        if (t < T[k + 1]) return V[k] + (t - T[k]) / (T[k + 1] - T[k]) * (V[k + 1] - V[k]);
    return V[n - 1];
}
static double interp_step(double t, const double *T, const double *R, int n) {
    double r = 0;
    for (int k = 0; k < n; k++) if (t >= T[k]) r = R[k];
    return r;
}
static inline double fq(int32_t v) { return v / 65536.0; }
static inline int32_t tq(double v) { return (int32_t)llround(v * 65536.0); }
static inline uint16_t tduty(double d) {
    long v = lround(d * 65536.0);
    return (uint16_t)(v < 0 ? 0 : (v > 65535 ? 65535 : v));
}

static void tick(Vhil_plant *m) { m->clk = 0; m->eval(); m->clk = 1; m->eval(); }

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    int scheme = argc > 1 ? atoi(argv[1]) : 1;
    const char *fn = argc > 2 ? argv[2] : "hil.csv";
    auto *m = new Vhil_plant;
    FILE *f = fopen(fn, "w");
    if (!f) { perror(fn); return 1; }

    m->rst = 1; m->step = 0; tick(m); tick(m); m->rst = 0;
    const long n = (long)(P_Tend / P_dt + 0.5), nc = (long)(P_Tc / P_dt + 0.5);
    const long nlog = (long)(1e-3 / P_dt + 0.5);
    double Vpv0 = fq(m->m_vpv), Ipv0 = fq(m->m_ipv), Ib0 = fq(m->m_ib);
    double Vbt0 = fq(m->m_vbt);
    double Db0 = (Vbt0 - P_Rb * Ib0) / P_Vref;   // matches plant_init()
    ctrl_state_t cs; ctrl_in_t ci; ctrl_out_t co = {};
    ems_ctrl_init(&cs, scheme, Vpv0, Ipv0, Ib0, Db0, fq(m->m_vuct));
    m->duty_pv = tduty(1.0 - Vpv0 / P_Vref); m->duty_bat = tduty(Db0);
    m->duty_uc = tduty(fq(m->m_vuct) / P_Vref); m->uc_en = 0;
    m->duty_a = m->duty_b = m->duty_c = tduty(0.5);
    m->load_tl = tq(P_TL);
    long cycles = 0;

    fprintf(f, "t,Vbus,Vpv,Ipv,Ib,Iuc,Vuc,w_rpm,wref_rpm,Te,mode_b,mode_uc,Dpv,Db,Duc\n");
    for (long k = 0; k < n; k++) {
        double t = k * P_dt;
        double G = interp_lin(t, IRR_T, IRR_G, N_IRR);
        m->irr_g = tq(G);
        if (k % nc == 0) {
            ci.t = t; ci.Vbus = fq(m->m_vbus); ci.Vpv = fq(m->m_vpv); ci.Ipv = fq(m->m_ipv);
            ci.Vb_t = fq(m->m_vbt); ci.Ib = fq(m->m_ib); ci.Vuc_t = fq(m->m_vuct);
            ci.Iuc = fq(m->m_iuc); ci.ia = fq(m->m_ia); ci.ib = fq(m->m_ib_ph);
            ci.theta_e = (double)m->m_theta / 4294967296.0 * 2.0 * M_PI;
            ci.w = fq(m->m_w); ci.G = G;
            ci.w_set_rpm = interp_step(t, SPEED_T, SPEED_R, N_SPEED);
            ems_ctrl_step(&cs, &ci, &co);
            m->duty_pv = tduty(co.Dpv); m->duty_bat = tduty(co.Db); m->duty_uc = tduty(co.Duc);
            m->uc_en = co.uc_en;
            m->duty_a = tduty(co.da); m->duty_b = tduty(co.db); m->duty_c = tduty(co.dc);
        }
        if (k % nlog == 0) {
            double Vuc = fq(m->m_vuct) + P_Resr * fq(m->m_iuc);
            fprintf(f, "%.6f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.4f,%g,%g,%.5f,%.5f,%.5f\n",
                    t, fq(m->m_vbus), fq(m->m_vpv), fq(m->m_ipv), fq(m->m_ib), fq(m->m_iuc), Vuc,
                    fq(m->m_w) * 30.0 / M_PI, (double)co.wref_rpm, fq(m->m_te),
                    (double)co.mode_b, (double)co.mode_uc, (double)co.Dpv, (double)co.Db,
                    (double)co.Duc);
        }
        m->step = 1; tick(m); cycles++; m->step = 0;
        while (m->busy) { tick(m); cycles++; }
    }
    fclose(f);
    printf("plant steps: %ld, clock cycles: %ld (%.1f cycles/step)\n", n, cycles,
           (double)cycles / n);
    m->final();
    delete m;
    return 0;
}
