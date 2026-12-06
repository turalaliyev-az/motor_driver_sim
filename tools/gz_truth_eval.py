#!/usr/bin/env python3
"""Gazebo-dakı HƏQİQİ qolun (fizika) Kartezian proqramı nə qədər dəqiq icra etdiyini ölçür.

master_demo yalnız node-ların bildirdiyini (encoderləri) görür: açıq döngülü J5-in reduktor boşluğu, reduktorların
elastikliyi və s. ona görünmür. Burada isə alət ucunun həqiqi yeri Gazebo-dan götürülür.

    # 1) Gazebo (robot_arm_gazebo) işləyir, həqiqi vəziyyəti yaz:
    gz topic -e -t /arm/truth/joint_state --json-output > truth.jsonl &
    # 2) proqramı icra et:
    ./build/master_demo -i udp -c -o out_gz
    # 3) qiymətləndir:
    python3 tools/gz_truth_eval.py truth.jsonl out_gz

Zaman uyğunlaşdırılması avtomatikdir: həqiqi alət ucunun komanda yoluna ən yaxşı oturduğu sürüşmə axtarılır.
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sim"))
from make_cart_viewer import fk_viewer, ros_to_viewer  # noqa: E402  (URDF ilə yoxlanmış FK)

DELAY = 0.006  # s: STREAM -> node interpolyasiyası (master_demo-dakı kimi)


def load_truth(path):
    t, q = [], []
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line.startswith("{"):
                continue
            m = json.loads(line)
            st = m.get("header", {}).get("stamp", {})
            qq = [0.0] * 6
            for j in m.get("joint", []):
                nm = j.get("name", "")
                if nm.startswith("joint_") and len(nm) == 7:
                    qq[int(nm[6]) - 1] = float(j.get("axis1", {}).get("position", 0.0))
            t.append(float(st.get("sec", 0)) + float(st.get("nsec", 0)) * 1e-9)
            q.append(qq)
    return np.array(t), np.degrees(np.array(q))


def seg_dist(p, a, b):
    ab = b - a
    L = float(ab @ ab)
    u = 0.0 if L < 1e-18 else float(np.clip((p - a) @ ab / L, 0.0, 1.0))
    return float(np.linalg.norm(p - (a + u * ab)))


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    tt, qt = load_truth(sys.argv[1])
    d = np.genfromtxt(os.path.join(sys.argv[2], "cart_run.csv"), delimiter=",", names=True)
    with open(os.path.join(sys.argv[2], "cart_summary.json"), encoding="utf-8") as fh:
        summ = json.load(fh)
    t = d["t"]
    seg = d["seg"].astype(int)
    qc = np.degrees(np.stack([d[f"qc{j}"] for j in range(1, 7)], 1))
    pc = ros_to_viewer(np.stack([d["pcx"], d["pcy"], d["pcz"]], 1))
    pr = ros_to_viewer(np.stack([d["prx"], d["pry"], d["prz"]], 1))
    if len(tt) < 100:
        sys.exit("həqiqi vəziyyət qeydi boşdur: Gazebo işləyirdimi?")

    # həqiqi alət ucu (eyni FK)
    ptruth = np.array([fk_viewer(q) for q in qt])

    # zaman sürüşməsi: komandanın 30 nöqtəsində həqiqi oynaqların komandaya ən yaxın olduğu sürüşmə (oynaq fəzası:
    # dayanmalar seçimi çaşdırmasın deyə hərəkət nümunələri)
    mv = np.nonzero(seg >= 0)[0]
    probe = mv[np.linspace(0, len(mv) - 1, 60).astype(int)]

    def cost(off):
        qi = np.stack([np.interp(t[probe] + off, tt, qt[:, j]) for j in range(6)], 1)
        return float(np.mean(np.abs(qi - qc[probe])))

    guess = tt[0] + 0.5
    grid = np.arange(tt[0] - t[0], tt[-1] - t[-1] + 1e-9, 0.02)
    if len(grid) == 0:
        sys.exit("həqiqi vəziyyət qeydi proqramdan qısadır")
    best = min(grid, key=cost)
    fine = np.arange(best - 0.03, best + 0.03, 0.001)
    off = min(fine, key=cost) + DELAY
    del guess

    def truth_at(tq):
        return np.stack([np.interp(tq + off, tt, ptruth[:, k]) for k in range(3)], -1), \
            np.stack([np.interp(tq + off, tt, qt[:, j]) for j in range(6)], -1)

    p_tr, q_tr = truth_at(t)
    names = [s["name"] for s in summ["segments"]]
    print(f"zaman sürüşməsi {off:.3f} s; həqiqi vəziyyət {len(tt)} nümunə ({len(tt) / (tt[-1] - tt[0]):.0f} Hz)")
    print(f"{'seqment':26s} {'yoldan maks':>11s} {'izl. rms':>9s} {'izl. maks':>9s}   (mm, HƏQİQİ alət ucu, Gazebo)")
    allp, allt = [], []
    for k, nm in enumerate(names):
        idx = np.nonzero(seg == k)[0]
        if len(idx) < 2:
            continue
        ref = pr[idx]
        dp = [min(seg_dist(p, ref[i - 1], ref[i]) for i in range(1, len(ref))) for p in p_tr[idx[::2]]]
        trk = np.linalg.norm(p_tr[idx] - pc[idx], axis=1)
        allp += dp
        allt += list(trk)
        print(f"{nm:26s} {max(dp) * 1e3:11.3f} {np.sqrt(np.mean(trk ** 2)) * 1e3:9.3f} {trk.max() * 1e3:9.3f}")
    allt = np.array(allt)
    print(f"{'CƏMİ':26s} {max(allp) * 1e3:11.3f} {np.sqrt(np.mean(allt ** 2)) * 1e3:9.3f} {allt.max() * 1e3:9.3f}")
    eq = np.abs(q_tr[mv] - qc[mv])
    print("oynaqların həqiqi xətası (komandadan), maks °: " +
          "  ".join(f"J{j + 1} {eq[:, j].max():.3f}" for j in range(6)))
    res = {"offset_s": round(off, 4), "path_max_mm": round(max(allp) * 1e3, 3),
           "trk_rms_mm": round(float(np.sqrt(np.mean(allt ** 2))) * 1e3, 3), "trk_max_mm": round(float(allt.max()) * 1e3, 3),
           "joint_max_deg": [round(float(eq[:, j].max()), 3) for j in range(6)]}
    with open(os.path.join(sys.argv[2], "truth_eval.json"), "w", encoding="utf-8") as fh:
        json.dump(res, fh, ensure_ascii=False, indent=1)
    print(json.dumps(res, ensure_ascii=False))


if __name__ == "__main__":
    main()
