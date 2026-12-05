#!/usr/bin/env python3
"""out/bus_J*.csv (bus_sim nəticəsi) -> out/bus_result.png"""
import glob
import os
import warnings

warnings.filterwarnings("ignore")
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HOLDS = [(1.5, 1.8), (3.0, 3.3)]
STREAM_STOP = 3.6

def best_delay(t, path, act, t_end):
    """Hərəkət zamanı RMS xətanı minimuma endirən sabit gecikmə (s)."""
    m = (t > 0.3) & (t < t_end)
    best = (1e9, 0.0)
    for d in np.arange(0.0, 0.006, 0.0001):
        e = act[m] - np.interp(t[m] - d, t, path)
        best = min(best, (float(np.sqrt(np.mean(e * e))), float(d)))
    return best[1]

files = sorted(glob.glob("out/bus_J*.csv"))
summary = []
if not files:
    raise SystemExit("out/bus_J*.csv yoxdur — əvvəl ./build/bus_sim işə salın")

fig, axes = plt.subplots(len(files), 2, figsize=(15, 2.6 * len(files)),
                         gridspec_kw=dict(width_ratios=[1, 1.4]), squeeze=False)
for row, path in zip(axes, files):
    with open(path) as fh:
        title = fh.readline().lstrip("# ").strip()
    d = np.genfromtxt(path, delimiter=",", skip_header=2)
    t, tgt, act = d[:, 0], d[:, 1], d[:, 3]
    delay = best_delay(t, tgt, act, STREAM_STOP)
    err = act - np.interp(t - delay, t, tgt)
    moving = (t > 0.3) & (t < STREAM_STOP) & (np.abs(np.gradient(tgt, t)) > 1.0)
    summary.append((title, delay * 1e3, np.max(np.abs(err[moving])), np.sqrt(np.mean(err[moving] ** 2))))

    ax = row[0]
    ax.plot(t, tgt, "--", color="0.5", lw=1, label="master hədəfi")
    ax.plot(t, act, color="C0", lw=1.2, label="çıxış valı (real)")
    ax.axvline(STREAM_STOP, color="C3", lw=0.8, ls=":")
    ax.set_title(f"{title}   (sabit gecikmə {delay * 1e3:.1f} ms)", fontsize=10, loc="left")
    ax.set_ylabel("°")
    ax.legend(loc="best", fontsize=7)

    te = t
    ax = row[1]
    ax.axhspan(-0.1, 0.1, color="C2", alpha=0.15, label="±0.1°")
    for a, b in HOLDS:
        ax.axvspan(a, b, color="0.85", alpha=0.6)
    ax.axvspan(STREAM_STOP, t[-1], color="C3", alpha=0.06, label="stream kəsilib")
    ax.plot(te, err, color="C1", lw=0.9)
    ax.axhline(0, color="0.6", lw=0.5)
    ax.set_ylim(-0.6, 0.6)
    ax.set_xlim(0, t[-1])
    ax.set_ylabel("xəta, °")
    ax.legend(loc="upper left", fontsize=7)

axes[-1][0].set_xlabel("vaxt, s")
axes[-1][1].set_xlabel("vaxt, s   (xəta = real − hədəf, sabit gecikmə çıxılıb; boz = dayanma pəncərələri)")
fig.tight_layout()
os.makedirs("out", exist_ok=True)
fig.savefig("out/bus_result.png", dpi=100)
print("Hərəkət zamanı izləmə xətası (sabit gecikmə çıxıldıqdan sonra):")
for name, dms, mx, rms in summary:
    print(f"  {name:28s} gecikmə {dms:4.1f} ms   maks {mx:6.3f}°   rms {rms:6.3f}°")
print("Qrafik: out/bus_result.png")
