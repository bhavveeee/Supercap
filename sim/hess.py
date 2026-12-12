"""Averaged-model simulation of the PV-battery-UC PMSM e-cart (DELCON 2026 paper).

Plant  : PV array + boost (eq. 1-2), battery buck-boost (eq. 3), UC buck-boost
         (eq. 4), 300 V DC bus, averaged two-level inverter, surface PMSM in
         the dq frame with FOC (eq. 5-8).
Control: scheme=1 -> SMC (PV) / backstepping (battery) / speed-gated SMC (UC)
         scheme=0 -> PI baseline (eq. 24)
EMS    : battery two-mode law (eq. 9), UC three-mode law with charge latch
         (eq. 10-11).

Plant integrates at dt (forward Euler, 5 us); controllers run every Tc.
Sign convention used here: Ibatt > 0 and Iuc > 0 mean DISCHARGE into the bus.
"""
import numpy as np
from numba import njit

from params import IDX, as_array, SPEED_T, SPEED_R, IRR_T, IRR_G

# compile-time index constants (numba cannot read dicts): I_<name> = index
globals().update({"I_" + k: v for k, v in IDX.items()})
LOG_COLS = ["t", "Vbus", "Vpv", "Ipv", "Ib", "Vb_t", "SoCb", "Iuc", "Vuc",
            "SoCuc", "w_rpm", "wref_rpm", "Te", "Te_ref", "id", "iq", "G",
            "mode_b", "mode_uc", "Vpv_ref", "Ppv", "Pb", "Puc", "Pinv",
            "Dpv", "Db", "Duc", "ib_ref", "iuc_ref"]


@njit(cache=True)
def sat(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


@njit(cache=True)
def sat_bl(s, phi):
    """Boundary-layer saturation, eq. 14."""
    r = s / phi
    return 1.0 if r > 1.0 else (-1.0 if r < -1.0 else r)


@njit(cache=True)
def pv_current(V, G, p):
    """Explicit single-diode-style array model fitted to Vmp/Imp/Voc/Isc."""
    Voc = p[I_Voc_mod]; Isc = p[I_Isc_mod]
    Vmp = p[I_Vmp_mod]; Imp = p[I_Imp_mod]
    C2 = (Vmp / Voc - 1.0) / np.log(1.0 - Imp / Isc)
    C1 = (1.0 - Imp / Isc) * np.exp(-Vmp / (C2 * Voc))
    Vm = V / p[I_Ns_pv]
    Im = Isc * G / 1000.0 - Isc * C1 * (np.exp(Vm / (C2 * Voc)) - 1.0)
    if Im < 0.0:
        Im = 0.0
    return Im * p[I_Np_pv]


@njit(cache=True)
def interp_step(t, T, R):
    """Piecewise-constant lookup (speed set-points)."""
    r = 0.0
    for k in range(T.shape[0]):
        if t >= T[k]:
            r = R[k]
    return r


@njit(cache=True)
def interp_lin(t, T, V):
    if t <= T[0]:
        return V[0]
    for k in range(T.shape[0] - 1):
        if t < T[k + 1]:
            a = (t - T[k]) / (T[k + 1] - T[k])
            return V[k] + a * (V[k + 1] - V[k])
    return V[-1]


@njit(cache=True)
def simulate(p, scheme, spT, spR, irT, irG, log_every, win_t0, win_t1):
    dt = p[I_dt]; Tc = p[I_Tc]; Tend = p[I_Tend]
    n = int(Tend / dt + 0.5)
    nc = int(Tc / dt + 0.5)
    Vref = p[I_Vref]; Cbus = p[I_Cbus]
    Dmin = p[I_Dmin]; Dmax = p[I_Dmax]
    pp = p[I_pp]; lam = p[I_lam]; Ls = p[I_Ls]; Rs = p[I_Rs]
    J = p[I_J]; Bf = p[I_Bf]; TL = p[I_TL]
    rpm2rad = np.pi / 30.0

    # ---------------- plant states ----------------
    Vbus = Vref
    G0 = interp_lin(0.0, irT, irG)
    Vpv = 145.0; Ipv = pv_current(Vpv, G0, p)
    SoCb = p[I_SoCb0]; V1b = 0.0; Ib = 0.0
    Vuc = p[I_Vuc0]; Iuc = 0.0
    id_ = 0.0; iq = 0.0; w = 0.0; th = 0.0   # w = mech rad/s

    # ---------------- controller states ----------------
    Dpv = 1.0 - Vpv / Vref
    OCV0 = p[I_Vb0] + p[I_Vb1] * SoCb
    # start from steady state: battery already absorbing the PV surplus
    Ib = -(Vpv * Ipv - Vref * Vref / p[I_Rload]) / OCV0
    Ib = sat(Ib, -p[I_Ib_max], p[I_Ib_max])
    V1b = Ib * p[I_R1b]
    Db = (OCV0 - V1b - (p[I_R0b] + p[I_Rb]) * Ib) / Vref; Duc = Vuc / Vref
    uc_on = False
    uc_fade = False
    Ipv_lp = Ipv
    xi_pv = 0.0; xi_v = 0.0; xi_i = 0.0; xi_uc = 0.0; xi_iu = 0.0
    ib_ref = Ib; ib_ref_prev = Ib; iuc_ref = 0.0
    xi_id = 0.0; xi_iq = 0.0; xi_w = 0.0
    vd = 0.0; vq = 0.0; iq_ref = 0.0; Te_ref = 0.0
    wref_ramp = 0.0
    Vpv_ref = 145.0; P_prev = 0.0; V_prev = 145.0; mppt_dir = 1.0
    mppt_acc = 0.0; mppt_cnt = 0
    n_mppt = int(p[I_T_mppt] / Tc + 0.5)
    mode_b = -1.0; mode_uc = 0.0
    # speed-rate window buffer (controller-rate samples)
    nw = int(p[I_Tw] / Tc + 0.5)
    wbuf = np.zeros(nw); wbi = 0
    latch_t = -1.0; prev_mode_uc = 0.0
    accel_active = False

    nlog = n // log_every + 1
    L = np.zeros((nlog, 29))
    li = 0
    # full-rate window for stator currents / torque
    w0 = int(win_t0 / dt); w1 = int(win_t1 / dt)
    W = np.zeros((max(w1 - w0, 1), 6))

    for k in range(n):
        t = k * dt
        G = interp_lin(t, irT, irG)
        # ================= CONTROLLERS (every Tc) =================
        if k % nc == 0:
            # ---- speed reference: set-point + rate limiter ----
            wset = interp_step(t, spT, spR)
            if wset > wref_ramp:
                wref_ramp = min(wset, wref_ramp + p[I_acc_rate] * Tc)
            elif wset < wref_ramp:
                wref_ramp = max(wset, wref_ramp - p[I_dec_rate] * Tc)
            # ---- EMS: battery mode, eq. 9 ----
            mode_b = 1.0 if G < p[I_Gth] else -1.0
            # ---- EMS: UC mode, eq. 10-11 (windowed speed rate) ----
            w_old = wbuf[wbi]
            wbuf[wbi] = wref_ramp; wbi = (wbi + 1) % nw
            dw = (wref_ramp - w_old) / p[I_Tw]
            if dw > p[I_dw_th]:
                m = 1.0
                accel_active = True
            elif dw < -p[I_dw_th]:
                m = -1.0
            else:
                m = 0.0
            if m == 0.0 and prev_mode_uc == -1.0 and latch_t < 0.0:
                latch_t = t                       # braking ended: start latch
            if m == -1.0:
                latch_t = -1.0
            if latch_t >= 0.0:
                if t - latch_t <= p[I_Tlatch]:
                    m = -1.0
                else:
                    latch_t = -1.0
            # accel pulse ends when w >= 0.993 w_ref (PAPER tolerance check)
            if m == 0.0 and accel_active and prev_mode_uc == 1.0:
                if w / rpm2rad < p[I_w_tol] * wref_ramp:
                    m = 1.0
                else:
                    accel_active = False
            if m != 1.0 and latch_t < 0.0 and m != -1.0:
                accel_active = False
            # entry check only: do not START a UC discharge pulse when the bus
            # is already above its band (PAPER, Sec. VII-D)
            if m == 1.0 and prev_mode_uc == 0.0 and Vbus > 1.02 * Vref:
                m = 0.0
            mode_uc = m
            prev_mode_uc = m
            if mode_uc != 0.0 and not uc_on:
                uc_on = True
                Duc = sat((Vuc - p[I_Resr] * Iuc) / Vbus, Dmin, Dmax)
            if mode_uc == 0.0 and uc_on and not uc_fade:
                uc_fade = True          # ramp UC current to zero, then gate off
            if mode_uc != 0.0:
                uc_fade = False

            # ---- FOC (identical in both schemes) ----
            wref = wref_ramp * rpm2rad
            ew = wref - w
            xi_w += ew * Tc
            iq_ref = p[I_kp_w] * ew + p[I_ki_w] * xi_w
            if iq_ref > p[I_iq_max]:
                iq_ref = p[I_iq_max]; xi_w -= ew * Tc
            elif iq_ref < -p[I_iq_max]:
                iq_ref = -p[I_iq_max]; xi_w -= ew * Tc
            Te_ref = 1.5 * pp * lam * iq_ref
            we = pp * w
            ed = 0.0 - id_; eq = iq_ref - iq
            xi_id += ed * Tc; xi_iq += eq * Tc
            vd = p[I_kp_id] * ed + p[I_ki_id] * xi_id - we * Ls * iq
            vq = p[I_kp_id] * eq + p[I_ki_id] * xi_iq + we * (Ls * id_ + lam)
            vmax = Vbus / np.sqrt(3.0)
            vm = np.sqrt(vd * vd + vq * vq)
            if vm > vmax:
                vd *= vmax / vm; vq *= vmax / vm

            # ---- MPPT (P&O) + curtailment ----
            mppt_acc += Vpv * Ipv; mppt_cnt += 1
            if mppt_cnt >= n_mppt:
                Pm = mppt_acc / mppt_cnt
                if Vbus > p[I_Vbus_curt]:
                    Vpv_ref += 4.0 * p[I_dV_mppt]   # move toward Voc
                else:
                    if Pm < 5.0:
                        # above Voc: no power, walk back down
                        Vpv_ref -= 4.0 * p[I_dV_mppt]; mppt_dir = -1.0
                    else:
                        if Pm <= P_prev:
                            mppt_dir = -mppt_dir
                        Vpv_ref += mppt_dir * p[I_dV_mppt]
                Vpv_ref = sat(Vpv_ref, 100.0, 0.98 * p[I_Ns_pv] * p[I_Voc_mod])
                P_prev = Pm; mppt_acc = 0.0; mppt_cnt = 0

            # ---- measured quantities ----
            Vb_t = p[I_Vb0] + p[I_Vb1] * SoCb - V1b - p[I_R0b] * Ib
            Vuc_t = Vuc - p[I_Resr] * Iuc
            i_inv = 1.5 * (vd * id_ + vq * iq) / Vbus
            i_rest = (1.0 - Dpv) * Ipv + Duc * Iuc * (1.0 if uc_on else 0.0) \
                - i_inv - Vbus / p[I_Rload]

            # ---- PV converter ----
            epv = Vpv_ref - Vpv
            xi_pv += epv * Tc
            Dff = 1.0 - Vpv_ref / Vbus
            if scheme == 1:
                spv = epv + p[I_lam_pv] * xi_pv
                u = p[I_kp_pv] * epv + p[I_ki_pv] * xi_pv \
                    + p[I_ks_pv] * sat_bl(spv, p[I_phi_pv])
            else:
                u = p[I_kp_pv_pi] * epv + p[I_ki_pv_pi] * xi_pv
            # boost: larger duty pulls more current -> lowers Vpv, hence minus
            # active damping of the input L-C (virtual series resistance on the
            # high-passed inductor current); same in both schemes. ASSUMED.
            Ipv_lp += (Ipv - Ipv_lp) * Tc / p[I_tau_damp]
            Dpv_u = Dff - u - p[I_Rd_pv] * (Ipv - Ipv_lp) / Vbus
            Dpv = sat(Dpv_u, Dmin, Dmax)
            if Dpv != Dpv_u:
                xi_pv -= epv * Tc          # anti-windup

            # ---- battery converter ----
            ev = Vref - Vbus
            xi_v += ev * Tc
            if scheme == 1:
                # step 1 (virtual control): bus-side current that gives
                # dev/dt = -k1 ev (+ integral), plus measured-current feedforward
                ibus_star = Cbus * p[I_k1] * ev + p[I_kvi] * xi_v - i_rest
                ib_cmd = ibus_star * Vbus / max(Vb_t, 50.0)
            else:
                ib_cmd = p[I_kp_vb_pi] * ev + p[I_ki_vb_pi] * xi_v
            # slew limiter (RC lag of battery) + clamp, PAPER Table I
            ds = p[I_Ib_slew] * Tc
            ib_ref = sat(ib_cmd, ib_ref - ds, ib_ref + ds)
            ib_ref = sat(ib_ref, -p[I_Ib_max], p[I_Ib_max])
            if ib_ref != ib_cmd and scheme == 0:
                xi_v -= ev * Tc
            ei = ib_ref - Ib
            if scheme == 1:
                # step 2: V = 1/2 ev^2 + 1/2 ei^2, choose D so that
                # Vdot = -k1 ev^2 - k2 ei^2 (eq. 19-20)
                dib = (ib_ref - ib_ref_prev) / Tc
                num = (Vb_t - p[I_Rb] * Ib) - p[I_Lb] * (dib + p[I_k2] * ei)
                den = Vbus + p[I_Lb] * ev / Cbus
                Db = sat(num / den, Dmin, Dmax)
            else:
                xi_i += ei * Tc
                Dff_b = Vb_t / Vbus
                Db_u = Dff_b - (p[I_kp_ib_pi] * ei + p[I_ki_ib_pi] * xi_i)
                Db = sat(Db_u, Dmin, Dmax)
                if Db != Db_u:
                    xi_i -= ei * Tc
            ib_ref_prev = ib_ref

            # ---- UC converter (gated) ----
            if uc_on:
                euc = Vref - Vbus          # bus-voltage error (see eq. 21 note)
                xi_uc += euc * Tc
                if scheme == 1:
                    suc = euc + p[I_lam_uc] * xi_uc
                    ic = p[I_kp_uc] * euc + p[I_ki_uc] * xi_uc \
                        + p[I_ks_uc] * sat_bl(suc, p[I_phi_uc])
                else:
                    ic = p[I_kp_vu_pi] * euc + p[I_ki_vu_pi] * xi_uc
                if mode_uc < 0.0 and Vuc < p[I_Vuc_rated] * 0.95:
                    ic -= p[I_kch_uc] * (p[I_Vuc_rated] * 0.95 - Vuc)
                if uc_fade:
                    r = p[I_Iuc_fade] * Tc
                    iuc_ref = sat(0.0, iuc_ref - r, iuc_ref + r)
                    xi_uc -= euc * Tc
                    if abs(iuc_ref) < 1e-9 and abs(Iuc) < 0.2:
                        uc_on = False; uc_fade = False
                        xi_uc = 0.0; xi_iu = 0.0; iuc_ref = 0.0
                else:
                    if mode_uc > 0.0:
                        iuc_ref = sat(ic, 0.0, p[I_Iuc_max])
                    elif p[I_latch_guard] > 0.0 and Vbus < 0.98 * Vref:
                        # guard (not in paper): let the UC support a sagging
                        # bus even inside the post-braking charge latch
                        iuc_ref = sat(ic, -p[I_Iuc_max], p[I_Iuc_max])
                    else:
                        iuc_ref = sat(ic, -p[I_Iuc_max], 0.0)
                    if iuc_ref != ic:
                        xi_uc -= euc * Tc
                eiu = iuc_ref - Iuc
                if scheme == 1:
                    Duc = sat((Vuc_t - p[I_Ruc] * Iuc - p[I_Luc] * p[I_k3] * eiu)
                              / Vbus, Dmin, Dmax)
                else:
                    xi_iu += eiu * Tc
                    Du_u = Vuc_t / Vbus - (p[I_kp_iu_pi] * eiu + p[I_ki_iu_pi] * xi_iu)
                    Duc = sat(Du_u, Dmin, Dmax)
                    if Duc != Du_u:
                        xi_iu -= eiu * Tc

        # ================= PLANT (every dt) =================
        Ipv_src = pv_current(Vpv, G, p)
        dIpv = (Vpv - p[I_Rpv] * Ipv - (1.0 - Dpv) * Vbus) / p[I_Lpv]
        dVpv = (Ipv_src - Ipv) / p[I_Cpv]
        OCV = p[I_Vb0] + p[I_Vb1] * SoCb
        Vb_term = OCV - V1b - p[I_R0b] * Ib
        dIb = (Vb_term - p[I_Rb] * Ib - Db * Vbus) / p[I_Lb]
        dV1 = (Ib - V1b / p[I_R1b]) / p[I_C1b]
        if uc_on:
            dIuc = (Vuc - p[I_Resr] * Iuc - p[I_Ruc] * Iuc - Duc * Vbus) / p[I_Luc]
        else:
            dIuc = 0.0
        # PMSM dq model (eq. 6-8), averaged inverter
        we = pp * w
        did = (vd - Rs * id_ + we * Ls * iq) / Ls
        diq = (vq - Rs * iq - we * Ls * id_ - we * lam) / Ls
        Te = 1.5 * pp * lam * iq
        dw_ = (Te - TL * (1.0 if w > 1.0 else w) - Bf * w) / J
        i_inv = 1.5 * (vd * id_ + vq * iq) / Vbus
        i_bus = (1.0 - Dpv) * Ipv + Db * Ib + (Duc * Iuc if uc_on else 0.0) \
            - i_inv - Vbus / p[I_Rload]
        dVbus = i_bus / Cbus

        Ipv += dIpv * dt
        if Ipv < 0.0:
            Ipv = 0.0                       # boost diode
        Vpv += dVpv * dt
        Ib += dIb * dt
        V1b += dV1 * dt
        SoCb -= Ib * dt / p[I_Qb]
        Iuc += dIuc * dt
        if not uc_on:
            Iuc = 0.0
        Vuc -= Iuc * dt / p[I_Cuc]
        id_ += did * dt; iq += diq * dt
        w += dw_ * dt; th += pp * w * dt
        Vbus += dVbus * dt

        if k >= w0 and k < w1:
            j = k - w0
            ia = id_ * np.cos(th) - iq * np.sin(th)
            ib_ = id_ * np.cos(th - 2.0944) - iq * np.sin(th - 2.0944)
            ic_ = id_ * np.cos(th + 2.0944) - iq * np.sin(th + 2.0944)
            W[j, 0] = t; W[j, 1] = ia; W[j, 2] = ib_; W[j, 3] = ic_
            W[j, 4] = Te; W[j, 5] = Te_ref

        if k % log_every == 0:
            r = L[li]
            r[0] = t; r[1] = Vbus; r[2] = Vpv; r[3] = Ipv; r[4] = Ib
            r[5] = Vb_term; r[6] = SoCb; r[7] = Iuc; r[8] = Vuc
            r[9] = (Vuc / p[I_Vuc_rated]) ** 2
            r[10] = w / rpm2rad; r[11] = wref_ramp; r[12] = Te; r[13] = Te_ref
            r[14] = id_; r[15] = iq; r[16] = G; r[17] = mode_b; r[18] = mode_uc
            r[19] = Vpv_ref; r[20] = Vpv * Ipv_src; r[21] = Vb_term * Ib
            r[22] = Vuc * Iuc; r[23] = i_inv * Vbus
            r[24] = Dpv; r[25] = Db; r[26] = Duc; r[27] = ib_ref; r[28] = iuc_ref
            li += 1
    return L[:li], W


def run(scheme, p=None, log_every=200, win=(12.0, 12.05)):
    arr = as_array(p)
    L, W = simulate(arr, scheme, SPEED_T, SPEED_R, IRR_T, IRR_G,
                    log_every, win[0], win[1])
    return {c: L[:, i] for i, c in enumerate(LOG_COLS)}, W
