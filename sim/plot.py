#!/usr/bin/env python3
"""out/*.csv fayllarından (C simulyasiyasının nəticəsi) qrafik çəkir -> out/result.png"""
import glob
import os
import warnings

warnings.filterwarnings("ignore")
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HOLD = [(1.9, 2.2), (3.2, 3.5), (4.1, 4.4)]

files = sorted(glob.glob("out/*.csv"))
if not files:
    raise SystemExit("out/*.csv yoxdur — əvvəl ./build/sim işə salın")

fig, axes = plt.subplots(len(files), 2, figsize=(15, 3.2 * len(files)),
                         gridspec_kw=dict(width_ratios=[1, 1.4]), squeeze=False)
for row, path in zip(axes, files):
    with open(path) as fh:
        title = fh.readline().lstrip("# ").strip()
    d = np.genfromtxt(path, delimiter=",", skip_header=2)
    t, sp, out, cur = d[:, 0], d[:, 1], d[:, 2], d[:, 3]

    ax = row[0]
    ax.plot(t, sp, "--", color="0.5", lw=1, label="setpoint")
    ax.plot(t, out, color="C0", lw=1.2, label="çıxış valı")
    ax.set_ylabel("bucaq, °")
    ax.set_title(title, fontsize=10, loc="left")
    ax.legend(loc="lower right", fontsize=8)
    ax2 = ax.twinx()
    ax2.plot(t, cur, color="C3", lw=0.5, alpha=0.4)
    ax2.set_ylabel("cərəyan, A", color="C3", fontsize=8)
    ax2.tick_params(axis="y", labelcolor="C3", labelsize=7)

    ax = row[1]
    ax.axhspan(-0.1, 0.1, color="C2", alpha=0.15, label="±0.1° hədəf")
    for a, b in HOLD:
        ax.axvspan(a, b, color="0.85", alpha=0.5)
    ax.plot(t, sp - out, color="C1", lw=1)
    ax.axhline(0, color="0.6", lw=0.5)
    ax.set_ylim(-0.8, 0.8)
    ax.set_ylabel("xəta, °")
    ax.legend(loc="upper right", fontsize=8)

axes[-1][0].set_xlabel("vaxt, s")
axes[-1][1].set_xlabel("vaxt, s  (boz zolaqlar = ölçmə pəncərələri)")
fig.tight_layout()
os.makedirs("out", exist_ok=True)
fig.savefig("out/result.png", dpi=110)
print("Qrafik: out/result.png")
