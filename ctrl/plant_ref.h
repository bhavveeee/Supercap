/* Floating-point averaged plant: the golden reference for hdl/hil_plant.v.
 * Same equations as sim/hess.py, with the inverter driven by three leg duties. */
#ifndef PLANT_REF_H
#define PLANT_REF_H

typedef struct {
    double Vbus, Vpv, Ipv, Ib, V1b, SoCb, Iuc, Vuc, id, iq, w, th;
} plant_t;

typedef struct {
    double Dpv, Db, Duc; int uc_en;
    double da, db, dc;
    double G, TL;
} plant_in_t;

typedef struct {               /* what the HIL "sensors" provide */
    double Vbus, Vpv, Ipv, Vb_t, Ib, Vuc_t, Iuc, ia, ib, ic, theta_e, w, Te;
} plant_meas_t;

double pv_array_current(double V, double G);
void plant_init(plant_t *x, double G0, double *Db0);
void plant_step(plant_t *x, const plant_in_t *u, double dt);
void plant_measure(const plant_t *x, plant_meas_t *m);

#endif
