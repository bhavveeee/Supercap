"""Run the paper's 25 s test with both control schemes, make the figures and
the Table V metrics. Usage:  python run_paper_profile.py [outdir]"""
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from hess import run

OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
    os.path.dirname(__file__), "..", "results")
os.makedirs(OUT, exist_ok=True)
VREF = 300.0


def metrics(d, t_skip=0.5):
    m = d["t"] >= t_skip
    t = d["t"][m]; V = d["Vbus"][m]
    dev = V - VREF
    band = np.abs(dev) <= 0.02 * VREF
    # settling: longest time from leaving the band to re-entering it for good
    out = ~band
    settle = 0.0
    k = 0
    while k < len(out):
        if out[k]:
            j = k
            while j < len(out) and out[j]:
                j += 1
            settle = max(settle, t[min(j, len(t) - 1)] - t[k])
            k = j
        else:
            k += 1
    n_exc = int(np.sum(np.diff(out.astype(int)) == 1))
    lo, hi = np.percentile(V[band] if band.any() else V, [1, 99])
    return {
        "steady_band_V": [round(float(lo), 1), round(float(hi), 1)],
        "peak_V": round(float(V.max()), 1),
        "min_V": round(float(V.min()), 1),
        "max_abs_dev_V": round(float(np.abs(dev).max()), 1),
        "overshoot_pct": round(float((V.max() - VREF) / VREF * 100), 2),
        "undershoot_pct": round(float((VREF - V.min()) / VREF * 100), 2),
        "time_in_2pct_band_pct": round(float(band.mean() * 100), 1),
        "worst_excursion_duration_s": round(float(settle), 3),
        "excursions_out_of_band": n_exc,
        "speed_err_rms_rpm": round(float(np.sqrt(np.mean(
            (d["w_rpm"][m] - d["wref_rpm"][m]) ** 2))), 2),
        "torque_err_peak_Nm": round(float(np.abs(d["Te"][m] - d["Te_ref"][m]).max()), 2),
        "battery_peak_current_A": round(float(np.abs(d["Ib"][m]).max()), 2),
        "battery_current_rate_peak_A_per_s": round(float(np.abs(
            np.diff(d["Ib"][m]) / np.diff(t)).max()), 1),
        "uc_peak_current_A": round(float(np.abs(d["Iuc"][m]).max()), 2),
        "battery_mode_changes": int(np.sum(np.diff(d["mode_b"][m]) != 0)),
    }


def main():
    res = {}
    data = {}
    for scheme, name in ((0, "PI"), (1, "SMC_BS_SMC")):
        d, W = run(scheme)
        data[name] = (d, W)
        res[name] = metrics(d)
        np.savez_compressed(os.path.join(OUT, f"log_{name}.npz"), **d, window=W)
    # sensitivity: EMS exactly as written in the paper (no latch guard) and a
    # slower battery slew limit
    from params import P
    p2 = dict(P); p2["latch_guard"] = 0.0; p2["Ib_slew"] = 30.0
    d2, _ = run(1, p2)
    res["SMC_BS_SMC_paper_EMS_no_guard_slew30"] = metrics(d2)
    data["noguard"] = (d2, None)
    with open(os.path.join(OUT, "table_v_metrics.json"), "w") as f:
        json.dump(res, f, indent=2)

    dP, _ = data["PI"]; dN, WN = data["SMC_BS_SMC"]

    # Fig. 2 equivalent: EMS mode selection
    fig, ax = plt.subplots(4, 1, figsize=(8, 7), sharex=True)
    ax[0].plot(dN["t"], dN["G"]); ax[0].axhline(500, ls="--", c="gray")
    ax[0].set_ylabel("G (W/m²)")
    ax[1].step(dN["t"], dN["mode_b"]); ax[1].set_ylabel("Mode_Bat")
    ax[2].plot(dN["t"], dN["wref_rpm"], "--", label="ref")
    ax[2].plot(dN["t"], dN["w_rpm"], label="actual"); ax[2].set_ylabel("Speed (r/min)")
    ax[2].legend(loc="upper left")
    ax[3].step(dN["t"], dN["mode_uc"]); ax[3].set_ylabel("Mode_UC")
    ax[3].set_xlabel("Time (s)")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig2_ems_modes.png"), dpi=150)

    # Fig. 3 equivalent: DC bus PI vs nonlinear
    fig, ax = plt.subplots(1, 2, figsize=(11, 3.6), sharey=True)
    for a, (d, ttl) in zip(ax, ((dP, "(a) PI control"),
                                (dN, "(b) SMC / backstepping / SMC"))):
        a.plot(d["t"], d["Vbus"], lw=0.8)
        a.axhspan(294, 306, color="green", alpha=0.12, label="±2 % band")
        a.set_title(ttl); a.set_xlabel("Time (s)"); a.grid(alpha=0.3)
    ax[0].set_ylabel("V_bus (V)"); ax[0].legend(loc="lower right")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig3_dc_bus.png"), dpi=150)

    fig, ax = plt.subplots(figsize=(8, 3.2))
    ax.plot(data["noguard"][0]["t"], data["noguard"][0]["Vbus"], lw=0.8,
            label="paper EMS as written, 30 A/s slew")
    ax.plot(dN["t"], dN["Vbus"], lw=0.8, label="with latch guard, 60 A/s slew")
    ax.axhspan(294, 306, color="green", alpha=0.12)
    ax.set_xlabel("Time (s)"); ax.set_ylabel("V_bus (V)"); ax.legend(); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig_sensitivity_latch.png"), dpi=150)

    # Fig. 4 equivalent: speed
    fig, ax = plt.subplots(figsize=(8, 3.2))
    ax.plot(dN["t"], dN["wref_rpm"], "--", label="reference")
    ax.plot(dN["t"], dN["w_rpm"], label="actual")
    ax.set_xlabel("Time (s)"); ax.set_ylabel("Speed (r/min)"); ax.legend(); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig4_speed.png"), dpi=150)

    # Fig. 5 equivalent: stator currents and torque
    fig, ax = plt.subplots(2, 1, figsize=(8, 5), sharex=True)
    for c, lbl in zip((1, 2, 3), "abc"):
        ax[0].plot(WN[:, 0], WN[:, c], label=f"i_{lbl}")
    ax[0].set_ylabel("Stator current (A)"); ax[0].legend(loc="upper right")
    ax[1].plot(WN[:, 0], WN[:, 5], "--", label="T_ref")
    ax[1].plot(WN[:, 0], WN[:, 4], label="T_e")
    ax[1].set_ylabel("Torque (N·m)"); ax[1].set_xlabel("Time (s)"); ax[1].legend()
    ax[1].set_ylim(0, 7)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig5_currents_torque.png"), dpi=150)

    # Extra: storage currents and powers (shows the UC taking the transients)
    fig, ax = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
    for d, nm in ((dP, "PI"), (dN, "SMC/BS/SMC")):
        ax[0].plot(d["t"], d["Ib"], lw=0.8, label=nm)
        ax[1].plot(d["t"], d["Iuc"], lw=0.8, label=nm)
    ax[0].set_ylabel("I_batt (A)"); ax[0].legend()
    ax[1].set_ylabel("I_uc (A)")
    ax[2].plot(dN["t"], dN["Ppv"], label="P_pv"); ax[2].plot(dN["t"], dN["Pb"], label="P_batt")
    ax[2].plot(dN["t"], dN["Puc"], label="P_uc"); ax[2].plot(dN["t"], dN["Pinv"], label="P_motor")
    ax[2].set_ylabel("Power (W)"); ax[2].set_xlabel("Time (s)"); ax[2].legend(ncol=4)
    for a in ax: a.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig_extra_storage.png"), dpi=150)

    print(json.dumps(res, indent=2))
    # markdown table
    keys = list(res["PI"].keys())
    with open(os.path.join(OUT, "table_v_metrics.md"), "w") as f:
        f.write("| Metric | " + " | ".join(res.keys()) + " |\n")
        f.write("|---" * (len(res) + 1) + "|\n")
        for k in keys:
            f.write(f"| {k} | " + " | ".join(str(res[c][k]) for c in res) + " |\n")


if __name__ == "__main__":
    main()
