#!/usr/bin/env python3
"""
DC motor + reduktor (backlash ilə) + encoderlər + kaskad PID simulyasiyası.

Məqsəd: çıxış valında 0.1° dəqiqliyə hansı konfiqurasiyada çatmaq olar?

İşə salmaq:   python3 sim.py
Nəticə:       sim_result.png  +  terminalda xəta cədvəli

Fizika 100 kHz addımla hesablanır. Kontrollerlər real firmware-dəki kimi
öz tezliklərində işləyir: cərəyan 20 kHz, sürət 5 kHz, mövqe 1 kHz.
PWM orta dəyər modeli ilə verilib (duty × Vbus); PWM dalğalanması modelləşdirilməyib.
"""
import math
import random
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

DEG = math.pi / 180.0

# --------------------------------------------------------------------------
# Motor və mexanika parametrləri — öz motorunuzun datasheet-inə görə dəyişin
# --------------------------------------------------------------------------
BASE = dict(
    Vbus=24.0,          # V     qida gərginliyi
    R=2.0,              # Ω     sarğı müqaviməti
    L=1.0e-3,           # H     sarğı induktivliyi
    Kt=0.05,            # Nm/A  moment sabiti (= Ke, V·s/rad)
    Jm=1.0e-5,          # kg·m² rotor ətaləti
    Tc_m=0.005,         # Nm    motor tərəfdə Coulomb sürtünməsi
    Ts_m=0.006,         # Nm    motor tərəfdə statik sürtünmə
    b_m=1e-6,           # Nm·s/rad
    N=100.0,            # reduksiya nisbəti
    backlash=1.0 * DEG, # rad   reduktor boşluğu (çıxış tərəfdə, tam)
    k_gear=2000.0,      # Nm/rad reduktor sərtliyi
    c_gear=2.0,         # Nm·s/rad reduktor sönümü
    JL=0.01,            # kg·m² yük ətaləti (robot qolu)
    Tc_L=0.3,           # Nm    yük tərəfdə Coulomb sürtünməsi
    Ts_L=0.4,           # Nm    yük tərəfdə statik sürtünmə
    b_L=0.01,           # Nm·s/rad
    T_grav=0.0,         # Nm    qravitasiya momenti (0 = üfüqi oynaq, ən pis hal)
    Imax=3.0,           # A     cərəyan limiti
    motor_cpr=2000,     # motor encoderi: count/dövr (500 xətt × 4)
    out_bits=14,        # çıxış absolyut encoderi (AS5047P = 14)
    out_noise=0.01 * DEG,  # çıxış encoder səs-küyü (rms)
    i_noise=0.01,       # A     cərəyan ölçmə səs-küyü (rms)
    feedback="motor",   # "motor"  = mövqe yalnız motor encoderindən
                        # "output" = mövqe yalnız çıxış encoderindən
                        # "dual"   = sərt döngü motor encoderində + çıxış encoderi yavaş düzəliş edir
    corr_bw_hz=2.0,     # Hz    "dual" rejimdə çıxış düzəlişinin sürəti
)

DT = 1e-5                       # fizika addımı, s (100 kHz)
DIV_CUR, DIV_VEL, DIV_POS = 5, 20, 100   # 20 kHz, 5 kHz, 1 kHz


# --------------------------------------------------------------------------
# Trayektoriya: trapezoid sürət profili ilə ardıcıl hərəkətlər
# --------------------------------------------------------------------------
MOVES = [  # (başlama vaxtı s, haradan °, haraya °)
    (0.2, 0.0, 90.0),    # böyük irəli hərəkət
    (2.2, 90.0, 60.0),   # geri hərəkət (backlash testi)
    (3.5, 60.0, 60.3),   # kiçik dəqiq addım (0.3°)
]
T_END = 4.4
VMAX = 90.0 * DEG    # çıxış, rad/s
AMAX = 360.0 * DEG   # çıxış, rad/s²
HOLD_WINDOWS = [(1.9, 2.2, "90° (irəli)"), (3.2, 3.5, "60° (geri)"), (4.1, 4.4, "60.3° (kiçik addım)")]


def trap(t, p0, p1, vmax, amax):
    d = p1 - p0
    s = math.copysign(1.0, d) if d else 1.0
    D = abs(d)
    ta = vmax / amax
    if D < vmax * ta:                    # üçbucaq profil
        ta = math.sqrt(D / amax)
        vpk = amax * ta
        tc = 0.0
    else:
        vpk = vmax
        tc = (D - vmax * ta) / vmax
    T = 2 * ta + tc
    if t <= 0:
        return p0, 0.0, T
    if t < ta:
        return p0 + s * 0.5 * amax * t * t, s * amax * t, T
    if t < ta + tc:
        return p0 + s * (0.5 * amax * ta * ta + vpk * (t - ta)), s * vpk, T
    if t < T:
        tr = T - t
        return p1 - s * 0.5 * amax * tr * tr, s * amax * tr, T
    return p1, 0.0, T


def trajectory(t):
    pos, vel = MOVES[0][1] * DEG, 0.0
    for (t0, a, b) in MOVES:
        if t >= t0:
            pos, vel, _ = trap(t - t0, a * DEG, b * DEG, VMAX, AMAX)
    return pos, vel


# --------------------------------------------------------------------------
# Karnopp sürtünmə modeli (ilişmə + sürüşmə)
# --------------------------------------------------------------------------
def friction_step(w, T, Tc, Ts, J, w_eps):
    if abs(w) < w_eps:
        if abs(T) <= Ts:
            return 0.0                    # ilişib qalır
        a = (T - math.copysign(Tc, T)) / J
    else:
        a = (T - math.copysign(Tc, w)) / J
    w_new = w + a * DT
    if w != 0.0 and w * w_new < 0.0:      # sürtünmə işarəni dəyişə bilməz
        w_new = 0.0
    return w_new


def clamp(x, lim):
    return lim if x > lim else (-lim if x < -lim else x)


# --------------------------------------------------------------------------
# Simulyasiya
# --------------------------------------------------------------------------
def simulate(p, seed=1):
    rnd = random.Random(seed)
    N, Kt = p["N"], p["Kt"]

    # --- kontroller əmsalları (sadə bandwidth-ə əsaslanan tuning) ---
    Tc_s, Tv_s = DIV_CUR * DT, DIV_VEL * DT
    wc = 2 * math.pi * 1000.0                    # cərəyan döngüsü 1 kHz
    Kp_i, Ki_i = p["L"] * wc, p["R"] * wc
    J_eff = p["Jm"] + p["JL"] / N**2
    wv = 2 * math.pi * 50.0                      # sürət döngüsü 50 Hz
    Kp_v = J_eff * wv / Kt
    Ki_v = Kp_v * wv / 4.0
    wo = 2 * math.pi * 300.0                     # sürət müşahidəçisi (PLL) 300 Hz
    Kp_o, Ki_o = 2 * wo, wo * wo
    Kp_pos = 2 * math.pi * 10.0                  # mövqe döngüsü 10 Hz
    K_corr = 2 * math.pi * p["corr_bw_hz"]       # "dual" düzəliş inteqratoru
    Tp_s = DIV_POS * DT

    cpr_step = 2 * math.pi / p["motor_cpr"]
    out_lsb = 2 * math.pi / (1 << p["out_bits"])
    half = p["backlash"] / 2.0

    # --- vəziyyət ---
    i = th_m = w_m = th_L = w_L = 0.0
    V = 0.0
    ci = vi = 0.0
    th_hat = w_hat = 0.0
    i_ref = w_ref = 0.0
    tgt = 0.0
    corr = 0.0

    n = int(T_END / DT)
    LOG_EVERY = 20
    log = np.zeros((n // LOG_EVERY + 1, 4))
    li = 0

    for k in range(n):
        t = k * DT

        # ---------------- mövqe döngüsü, 1 kHz ----------------
        if k % DIV_POS == 0:
            tgt, vff = trajectory(t)
            motor_pos = math.floor(th_m / cpr_step) * cpr_step / N
            raw = th_L + rnd.gauss(0.0, p["out_noise"])
            out_pos = math.floor(raw / out_lsb + 0.5) * out_lsb
            if p["feedback"] == "output":
                e = tgt - out_pos
            elif p["feedback"] == "dual":
                # çıxış xətası yavaş inteqrallanır və motor hədəfinə əlavə olunur:
                # boşluq və reduktor xətası beləcə "yeyilir", amma sərt döngü
                # backlash-ın içində qalmır → yellənmə olmur
                corr += K_corr * (tgt - out_pos) * Tp_s
                e = tgt + corr - motor_pos
            else:
                e = tgt - motor_pos
            w_ref = N * (Kp_pos * e + vff)

        # ---------------- sürət döngüsü, 5 kHz ----------------
        if k % DIV_VEL == 0:
            ew = w_ref - w_hat
            vi = clamp(vi + Ki_v * ew * Tv_s, p["Imax"])
            i_ref = clamp(Kp_v * ew + vi, p["Imax"])

        # ---------------- cərəyan döngüsü + encoder müşahidəçisi, 20 kHz ----------------
        if k % DIV_CUR == 0:
            th_meas = math.floor(th_m / cpr_step) * cpr_step
            eo = th_meas - th_hat
            w_hat += Ki_o * eo * Tc_s
            th_hat += (w_hat + Kp_o * eo) * Tc_s

            i_meas = i + rnd.gauss(0.0, p["i_noise"])
            ei = i_ref - i_meas
            ci_new = ci + Ki_i * ei * Tc_s
            u = Kp_i * ei + ci_new + Kt * w_hat      # + əks-EMF feedforward
            if abs(u) <= p["Vbus"]:
                ci = ci_new                          # anti-windup
            V = clamp(u, p["Vbus"])

        # ---------------- fizika, 100 kHz ----------------
        di = (V - p["R"] * i - Kt * w_m) / p["L"]

        d = th_m / N - th_L
        dd = w_m / N - w_L
        if d > half:
            Tg = max(0.0, p["k_gear"] * (d - half) + p["c_gear"] * dd)
        elif d < -half:
            Tg = min(0.0, p["k_gear"] * (d + half) + p["c_gear"] * dd)
        else:
            Tg = 0.0                                  # dişlər boşluqdadır

        Tm = Kt * i - Tg / N - p["b_m"] * w_m
        TL = Tg - p["T_grav"] * math.cos(th_L) - p["b_L"] * w_L

        w_m = friction_step(w_m, Tm, p["Tc_m"], p["Ts_m"], p["Jm"], 1e-4)
        w_L = friction_step(w_L, TL, p["Tc_L"], p["Ts_L"], p["JL"], 1e-5)

        i += di * DT
        th_m += w_m * DT
        th_L += w_L * DT

        if k % LOG_EVERY == 0:
            log[li] = (t, tgt, th_L, i)
            li += 1

    return log[:li]


def stats(log):
    t, err = log[:, 0], (log[:, 1] - log[:, 2]) / DEG
    out = []
    for (a, b, name) in HOLD_WINDOWS:
        m = (t >= a) & (t < b)
        out.append((name, np.max(np.abs(err[m])), err[m][-1]))
    return out


# --------------------------------------------------------------------------
# Ssenarilər
# --------------------------------------------------------------------------
SCENARIOS = [
    ("A: backlash yox, yalnız motor encoderi", dict(backlash=0.0, feedback="motor")),
    ("B: backlash 1°, yalnız motor encoderi", dict(feedback="motor")),
    ("C: backlash 1°, çıxışda 14-bit encoder", dict(feedback="output")),
    ("D: backlash 1°, ikili döngü (motor + çıxış 14-bit)", dict(feedback="dual")),
]


def main():
    results = []
    for name, over in SCENARIOS:
        p = dict(BASE, **over)
        print(f"Hesablanır: {name} ...", flush=True)
        results.append((name, simulate(p)))

    print("\nDayanma zamanı çıxış valının xətası (son 0.3 s), dərəcə:")
    print(f"{'Ssenari':52s} " + " ".join(f"{w[2]:>22s}" for w in HOLD_WINDOWS))
    for name, log in results:
        row = []
        for (_, mx, last) in stats(log):
            ok = "OK " if mx <= 0.1 else "XX "
            row.append(f"{ok}maks {mx:6.3f}")
        print(f"{name:52s} " + " ".join(f"{r:>22s}" for r in row))
    print("\nOK = |xəta| ≤ 0.1° bütün dayanma müddətində, XX = hədəf keçilməyib")

    fig, axes = plt.subplots(len(results), 2, figsize=(15, 3.2 * len(results)),
                             gridspec_kw=dict(width_ratios=[1, 1.4]))
    for row, (name, log) in zip(axes, results):
        t, tgt, th, cur = log[:, 0], log[:, 1] / DEG, log[:, 2] / DEG, log[:, 3]
        err = tgt - th
        ax = row[0]
        ax.plot(t, tgt, "--", color="0.5", lw=1, label="hədəf")
        ax.plot(t, th, color="C0", lw=1.2, label="çıxış valı")
        ax.set_ylabel("bucaq, °")
        ax.set_title(name, fontsize=10, loc="left")
        ax.legend(loc="lower right", fontsize=8)
        ax2 = ax.twinx()
        ax2.plot(t, cur, color="C3", lw=0.5, alpha=0.4)
        ax2.set_ylabel("cərəyan, A", color="C3", fontsize=8)
        ax2.tick_params(axis="y", labelcolor="C3", labelsize=7)

        ax = row[1]
        ax.axhspan(-0.1, 0.1, color="C2", alpha=0.15, label="±0.1° hədəf")
        for (a, b, _) in HOLD_WINDOWS:
            ax.axvspan(a, b, color="0.85", alpha=0.5)
        ax.plot(t, err, color="C1", lw=1)
        ax.set_ylim(-0.8, 0.8)
        ax.set_ylabel("xəta, °")
        ax.axhline(0, color="0.6", lw=0.5)
        ax.legend(loc="upper right", fontsize=8)
    axes[-1][0].set_xlabel("vaxt, s")
    axes[-1][1].set_xlabel("vaxt, s  (boz zolaqlar = ölçmə pəncərələri)")
    fig.tight_layout()
    fig.savefig("sim_result.png", dpi=110)
    print("Qrafik: sim_result.png")


if __name__ == "__main__":
    main()
