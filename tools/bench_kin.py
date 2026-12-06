#!/usr/bin/env python3
"""make bench: firmware/kin funksiyalarının bir çağırışına düşən instruksiya sayı (valgrind callgrind).

Real MCU olmadan təxmin: x86-64 skalyar instruksiyası ≈ 1–2 MCU dövrü (bax: sim/bench_kin.c).
"""
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BIN = os.path.join(ROOT, "build", "bench_kin")
OUT = os.path.join(ROOT, "build", "callgrind.kin.out")

# (funksiya, çağırış sayı, izah)
ROWS = [
    ("bench_se3_exp", 1000, "lie_se3_exp"),
    ("bench_se3_log", 1000, "lie_se3_log"),
    ("bench_se3_jl", 1000, "lie_se3_jl (6×6 sol Yakobian)"),
    ("bench_fk", 1000, "kin_fk (6 oynaq)"),
    ("bench_fk_jacobian_body", 1000, "kin_fk_jacobian_body"),
    ("bench_dls", 1000, "kin_dls (6×6 Xoleski)"),
    ("bench_servo", 1000, "kin_servo"),
    ("bench_cart_step", 1000, "cart_step (hər stream dövrü)"),
    ("bench_ik", 100, "kin_ik (cart_move_to-da bir dəfə)"),
]
MCU = (("Cortex-M4F", 168e6), ("ESP32-S3", 240e6))
PERIOD_S = 2e-3


def main():
    try:
        subprocess.run(["valgrind", "--tool=callgrind", f"--callgrind-out-file={OUT}", BIN], check=True,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        ann = subprocess.run(["callgrind_annotate", "--inclusive=yes", "--threshold=100", OUT], check=True, capture_output=True,
                             text=True).stdout
    except (OSError, subprocess.CalledProcessError) as e:
        sys.exit(f"bench: valgrind/callgrind_annotate işləmədi: {e}")
    ir = {}
    for line in ann.splitlines():
        m = re.match(r"^\s*([\d,]+)\s+\(\s*[\d.]+%\)\s+\S*:(bench_\w+)\b", line)
        if m:
            ir[m.group(2)] = int(m.group(1).replace(",", ""))

    print("firmware/kin: bir çağırışa düşən instruksiya (x86-64, -O2, skalyar) və MCU üçün təxmin (1–2 dövr/instr.)")
    hdr = f"{'funksiya':38s} {'instr.':>8s}"
    for name, _ in MCU:
        hdr += f" {name + ', µs':>16s}"
    print(hdr)
    for fn, n, label in ROWS:
        if fn not in ir:
            print(f"{label:38s} {'?':>8s}")
            continue
        per = ir[fn] / n
        row = f"{label:38s} {per:8.0f}"
        for _, f in MCU:
            row += f" {per / f * 1e6:7.0f} – {2 * per / f * 1e6:5.0f}"
        print(row)
        if fn == "bench_cart_step":
            worst = 2 * per / MCU[0][1]
            cart_share = worst / PERIOD_S * 100
    print(f"cart_step ən pis halda (M4F, 2 dövr/instr.) 2 ms stream dövrünün {cart_share:.0f}%-i.")


if __name__ == "__main__":
    main()
