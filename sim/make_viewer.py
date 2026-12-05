#!/usr/bin/env python3
"""bus_sim nəticəsi (out/bus_*.csv, out/bus_summary.json) -> out/viewer/ (index.html + data.js).

Brauzerdə out/viewer/index.html faylını açın: interaktiv oynadıcı.
"""
import glob
import json
import os
import shutil

import numpy as np

DT = 0.002          # oynadıcı üçün vaxt addımı, s
STOP_GUESS = 3.6
HERE = os.path.dirname(os.path.abspath(__file__))


def best_delay(t, path, act, t_end):
    """Hərəkət zamanı RMS xətanı minimuma endirən sabit gecikmə (s)."""
    m = (t > 0.3) & (t < t_end)
    best = (1e9, 0.0)
    for d in np.arange(0.0, 0.006, 0.0001):
        e = act[m] - np.interp(t[m] - d, t, path)
        best = min(best, (float(np.sqrt(np.mean(e * e))), float(d)))
    return best[1]


def rnd(a, n):
    return [round(float(v), n) + 0.0 for v in a]  # +0.0: "-0.0" olmasın


def main():
    with open("out/bus_summary.json") as fh:
        summary = json.load(fh)
    stop = summary.get("stream_stop_s", STOP_GUESS)
    files = sorted(glob.glob("out/bus_J*.csv"))
    if not files:
        raise SystemExit("out/bus_J*.csv yoxdur: əvvəl ./build/bus_sim işə salın")

    joints = []
    t_end = None
    for k, path in enumerate(files):
        d = np.genfromtxt(path, delimiter=",", skip_header=2)
        t, tgt, act, st = d[:, 0], d[:, 1], d[:, 3], d[:, 4].astype(int)
        if t_end is None:
            t_end = float(t[-1])
        delay = best_delay(t, tgt, act, stop)
        err = act - np.interp(t - delay, t, tgt)
        g = np.arange(0.0, t_end + 1e-9, DT)
        idx = np.clip(np.searchsorted(t, g), 0, len(t) - 1)
        joints.append({
            "kind": summary["joints"][k]["kind"],
            "delay_ms": round(delay * 1e3, 1),
            "tgt": rnd(np.interp(g, t, tgt), 3),
            "act": rnd(np.interp(g, t, act), 3),
            "err": rnd(np.interp(g, t, err), 4),
            "st": [int(v) for v in st[idx]],
        })

    fr = np.genfromtxt("out/bus_frames.csv", delimiter=",", skip_header=1, dtype=np.int64)
    frames = {
        "t": fr[:, 0].tolist(), "b": fr[:, 1].tolist(), "id": fr[:, 2].tolist(),
        "src": fr[:, 3].tolist(), "drop": fr[:, 5].tolist(), "dup": fr[:, 6].tolist(),
    }

    ready = summary["all_ready_ms"] / 1000.0
    wd = stop + max(j["timeout_ms"] for j in summary["joints"]) / 1000.0
    events = [
        {"t": ready, "txt": "Bütün oynaqlar hazırdır, stream başlayır"},
        {"t": 0.3, "txt": "1-ci hərəkət"},
        {"t": 1.5, "txt": "Ölçmə 1: dayanma xətası"},
        {"t": 1.8, "txt": "2-ci hərəkət, geriyə (boşluq keçilir)"},
        {"t": 3.0, "txt": "Ölçmə 2: dayanma xətası"},
        {"t": 3.3, "txt": "3-cü hərəkət"},
        {"t": stop, "txt": "Master dondu: STREAM kəsildi"},
        {"t": wd, "txt": "Watchdog: oynaqlar özləri dayandı"},
    ]
    phases = [
        {"a": 0.0, "b": ready, "txt": "Açılış: node-lar INFO göndərir, master STATUS_DIV yazır və ENABLE edir."},
        {"a": ready, "b": 0.3, "txt": "Hazır: master hər 2 ms-də 2 STREAM çərçivəsi göndərir (hər biri 3 oynaq), oynaqlar yerində durur."},
        {"a": 0.3, "b": 1.3, "txt": "1-ci hərəkət: altı oynaq eyni anda hərəkət edir. Çərçivələrin 1%-i itir, node-lar boşluğu ekstrapolyasiya ilə keçir."},
        {"a": 1.3, "b": 1.5, "txt": "Oturma: hədəf dayanıb, ikili döngü son xətanı düzəldir."},
        {"a": 1.5, "b": 1.8, "txt": "Ölçmə pəncərəsi 1: dayanma xətası burada ölçülür."},
        {"a": 1.8, "b": 2.8, "txt": "2-ci hərəkət, əks istiqamətdə: reduktor boşluğu keçilir, ona görə əvvəldə qısa xəta piki var."},
        {"a": 2.8, "b": 3.0, "txt": "Oturma."},
        {"a": 3.0, "b": 3.3, "txt": "Ölçmə pəncərəsi 2."},
        {"a": 3.3, "b": stop, "txt": "3-cü hərəkət başlayır…"},
        {"a": stop, "b": wd, "txt": "Master dondu: node-lar son sürətlə 2 period ekstrapolyasiya edir, sonra watchdog işə düşür."},
        {"a": wd, "b": t_end + 1.0, "txt": "Watchdog: hər oynaq acc_stop təcili ilə özü dayandı və TIMEOUT bitini qoydu. Master olmadan da təhlükəsizdir."},
    ]

    sim = {"dt": DT, "joints": joints, "frames": frames, "summary": summary,
           "events": events, "phases": phases}
    os.makedirs("out/viewer", exist_ok=True)
    with open("out/viewer/data.js", "w", encoding="utf-8") as fh:
        fh.write("window.SIM=")
        json.dump(sim, fh, ensure_ascii=False, separators=(",", ":"))
        fh.write(";\n")
    shutil.copy(os.path.join(HERE, "viewer", "index.html"), "out/viewer/index.html")
    kb = os.path.getsize("out/viewer/data.js") / 1024
    print(f"out/viewer/index.html + data.js ({kb:.0f} KB, {len(frames['t'])} çərçivə)")


if __name__ == "__main__":
    main()
