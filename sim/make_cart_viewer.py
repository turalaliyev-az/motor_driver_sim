#!/usr/bin/env python3
"""master_demo -c -o out qeydi (out/cart_run.csv, out/cart_summary.json) -> out/cart_viewer/ (index.html + data.js).

    make cart-viewer      (node_emu + master_demo -c -o out + bu skript)

Brauzerdə out/cart_viewer/index.html faylını açın: Kartezian proqramın interaktiv oynadıcısı.
Skript həm də yoxlayır ki, oynadıcıdakı 3D qolun kinematikası (JS) firmware/kin modeli (C) ilə üst-üstə düşür.
"""
import json
import os
import shutil
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
STEP = 2  # 2 ms qeyddən hər 2-ci sətir: oynadıcıda 4 ms addım
JOINTS = [("J1 baza", "dc"), ("J2 çiyin", "dc"), ("J3 dirsək", "dc"), ("J4 bilək əyilməsi", "dc"),
          ("J5 bilək fırlanması", "stepper"), ("J6 flans", "stepper")]
KINDS = ["düz xətt", "yerində fırlanma", "vint"]

# oynadıcının 3D qolu (sim/cart_viewer/index.html, ARM və JROT): Y yuxarı, bucaqlar dərəcə ilə
ARM = dict(hs=0.34, l2=0.42, l3=0.36, lw=0.10, lt1=0.09, lt2=0.10)


def _r(axis, a):
    c, s = np.cos(a), np.sin(a)
    if axis == "x":
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == "y":
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def fk_viewer(q_deg):
    """JS fk()-nin eynisi: alət ucunun mövqeyi oynadıcının çərçivəsində (X, Y yuxarı, Z)."""
    q = np.radians(q_deg)
    rs = [_r("y", q[0]), _r("z", q[1]), _r("z", q[2] - np.pi / 2), _r("z", -q[3]), _r("y", q[4]), _r("x", q[5])]
    off = [(0, ARM["hs"], 0), (0, ARM["l2"], 0), (0, ARM["l3"], 0), (0, ARM["lw"], 0), (ARM["lt1"], 0, 0),
           (ARM["lt2"], 0, 0)]
    R, p = rs[0], np.zeros(3)
    for k in range(6):
        p = p + R @ np.array(off[k])
        if k < 5:
            R = R @ rs[k + 1]
    return p


def ros_to_viewer(p):
    """base_link (Z yuxarı) -> oynadıcı (Y yuxarı): (x, y, z) -> (x, z, −y)."""
    return np.stack([p[..., 0], p[..., 2], -p[..., 1]], axis=-1)


def rnd(a, n):
    return [round(float(v), n) + 0.0 for v in np.ravel(a)]  # +0.0: "-0.0" olmasın


def main():
    src = sys.argv[1] if len(sys.argv) > 1 else "out"
    try:
        d = np.genfromtxt(os.path.join(src, "cart_run.csv"), delimiter=",", names=True)
        with open(os.path.join(src, "cart_summary.json"), encoding="utf-8") as fh:
            summ = json.load(fh)
    except OSError as e:
        sys.exit(f"{e}\nƏvvəl qeydi yaradın: make cart-viewer (və ya ./build/master_demo -c -o {src})")

    t = d["t"]
    seg = d["seg"].astype(int)
    hseg = d["hseg"].astype(int)
    qc = np.degrees(np.stack([d[f"qc{j}"] for j in range(1, 7)], 1))
    qm = np.degrees(np.stack([d[f"qm{j}"] for j in range(1, 7)], 1))
    pc = np.stack([d["pcx"], d["pcy"], d["pcz"]], 1)
    pr = np.stack([d["prx"], d["pry"], d["prz"]], 1)
    n = len(t)

    # 1) oynadıcının qolu = firmware/kin modeli (URDF-dən): eyni q -> eyni alət ucu
    idx = np.linspace(0, n - 1, 400).astype(int)
    dev = max(np.linalg.norm(fk_viewer(qc[i]) - ros_to_viewer(pc[i])) for i in idx)
    if dev > 2e-5:
        sys.exit(f"oynadıcının kinematikası firmware/kin modelindən {dev * 1e3:.3f} mm fərqlənir: ARM/JROT-u yoxlayın")
    print(f"yoxlama: oynadıcının FK-sı ilə firmware/kin FK-sı arasında maks fərq {dev * 1e6:.1f} µm")

    # 2) hər oynağın izləmə xətası və onun alət ucuna payı (digər oynaqlar ideal olsaydı)
    lag = int(round(summ["delay_ms"] / summ["period_ms"]))
    qref = np.vstack([np.repeat(qc[:1], lag, 0), qc[:n - lag]])  # komanda, gecikmə çıxılıb
    mv = seg >= 0
    p_ref = np.array([fk_viewer(q) for q in qref[mv]])
    joints = []
    for j, (name, kind) in enumerate(JOINTS):
        e = qm[mv, j] - qref[mv, j]
        qq = qref[mv].copy()
        qq[:, j] = qm[mv, j]
        tcp = np.linalg.norm(np.array([fk_viewer(q) for q in qq]) - p_ref, axis=1) * 1e3
        # komandanın istiqaməti dəyişən anlar (reduktor boşluğu burada keçilir): sürət > 0.5°/s olan
        # nümunələrin işarəsi əvvəlki hərəkətinkindən fərqlidirsə
        v = np.diff(qc[:, j]) / (summ["period_ms"] * 1e-3)
        rev_t, sgn = [], 0
        for i in np.nonzero(np.abs(v) > 0.5)[0]:
            if sgn and np.sign(v[i]) != sgn:
                rev_t.append(round(float(t[i]), 3))
            sgn = np.sign(v[i])
        rev = sorted({int(seg[int(round(x / (t[1] - t[0])))]) for x in rev_t} - {-1})
        # böyük xəta pikləri (> 0.3°) istiqamət dəyişəndən nə qədər sonra
        tm = t[mv]
        pk = [i for i in range(1, len(e) - 1) if abs(e[i]) > 0.3 and abs(e[i]) >= abs(e[i - 1]) and abs(e[i]) >= abs(e[i + 1])]
        after = [min((tm[i] - x for x in rev_t if x <= tm[i]), default=None) for i in pk]
        near = [a for a in after if a is not None and a < 0.6]
        joints.append({"name": name, "kind": kind, "rms_deg": round(float(np.sqrt(np.mean(e * e))), 4),
                       "max_deg": round(float(np.abs(e).max()), 3), "tcp_rms_mm": round(float(np.sqrt(np.mean(tcp ** 2))), 3),
                       "tcp_max_mm": round(float(tcp.max()), 3), "rev": rev, "rev_t": rev_t,
                       "peaks": len(pk), "peaks_after_rev": len(near),
                       "peak_lag_s": round(float(np.median(near)), 3) if near else None})

    k = np.arange(0, n, STEP)
    cart = {
        "dt": summ["period_ms"] * STEP / 1000.0,
        "n": int(len(k)),
        "fk_dev_um": round(float(dev) * 1e6, 1),
        "summary": summ,
        "kinds": KINDS,
        "joints": joints,
        "qc": [rnd(qc[k, j], 3) for j in range(6)],
        "qm": [rnd(qm[k, j], 3) for j in range(6)],
        "pr": rnd(ros_to_viewer(pr[k]), 5),
        "seg": [int(v) for v in seg[k]],
        "hseg": [int(v) for v in hseg[k]],
        "etrk": rnd(d["e_trk"][k] * 1e3, 3),
        "epath": rnd(np.where(d["e_path"][k] >= 0, d["e_path"][k] * 1e3, -1), 3),
    }
    out = os.path.join("out", "cart_viewer")
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "data.js"), "w", encoding="utf-8") as fh:
        fh.write("window.CART=")
        json.dump(cart, fh, ensure_ascii=False, separators=(",", ":"))
        fh.write(";\n")
    shutil.copy(os.path.join(HERE, "cart_viewer", "index.html"), os.path.join(out, "index.html"))
    kb = os.path.getsize(os.path.join(out, "data.js")) / 1024
    print(f"{out}/index.html + data.js ({kb:.0f} KB, {t[-1]:.1f} s, {len(summ['segments'])} seqment)")
    for jt in joints:
        print(f"  {jt['name']:22s} izləmə rms {jt['rms_deg']:.3f}°, maks {jt['max_deg']:.3f}° -> alət ucunda "
              f"rms {jt['tcp_rms_mm']:.2f} mm, maks {jt['tcp_max_mm']:.2f} mm; istiqamət {len(jt['rev_t'])} dəfə "
              f"dəyişir; >0.3° piklərin {jt['peaks_after_rev']}/{jt['peaks']}-i dönüşdən sonrakı 0.6 s-də "
              f"(median {jt['peak_lag_s']} s)")


if __name__ == "__main__":
    main()
