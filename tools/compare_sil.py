"""Compare two closed-loop logs (Python .npz or C/Verilator .csv).
Usage: python tools/compare_sil.py <reference> <test>"""
import sys
import numpy as np

def load(fn):
    return np.load(fn) if fn.endswith(".npz") else np.genfromtxt(fn, delimiter=",", names=True)


py = load(sys.argv[1]); c = load(sys.argv[2])
n = min(len(py["t"]), len(c["t"]))
out = {}
for k in ("Vbus", "Ib", "Iuc", "Vpv", "w_rpm"):
    e = np.abs(py[k][:n] - c[k][:n])
    out[k] = (float(e.max()), float(np.sqrt(np.mean(e ** 2))))
    print(f"{k:6s} max|err| = {e.max():9.4f}   rms = {np.sqrt(np.mean(e**2)):9.5f}")
m = c["t"][:n] >= 0.5
V = c["Vbus"][:n][m]
print(f"C log: Vbus {V.min():.1f}..{V.max():.1f} V, in ±2 % band {np.mean(abs(V-300)<=6)*100:.1f} %")
