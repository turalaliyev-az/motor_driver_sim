/*
 * test_bl — reduktor boşluğunun kompensasiyası (firmware/backlash.c) və onu istifadə edən döngülər.
 *
 * Hər test bir oynağı (firmware + fizika modeli, 10 µs addım, ISR 20 kHz, mövqe döngüsü 1 kHz) eyni
 * trayektoriya ilə iki dəfə sürür: kompensasiyalı və kompensasiyasız. Trayektoriya master-in STREAM-i kimidir:
 * 2 ms-dən bir 0.01°-yə yuvarlaqlaşdırılmış nöqtə, aralar xətti interpolyasiya. İçində dayanmalı və dayanmasız
 * dönüşlər var.
 *
 *   make test   (build/test_bl)
 */
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "canproto.h"
#include "motor_ctrl.h"
#include "node_hw.h"
#include "plant.h"
#include "stepper_ctrl.h"
#include "stepper_plant.h"

#define PI_D 3.14159265358979323846
#define DEG  (PI_D / 180.0)

static int n_pass, n_fail;

static void check(bool ok, const char *what)
{
    if (ok) {
        n_pass++;
    } else {
        n_fail++;
        printf("    UĞURSUZ: %s\n", what);
    }
}

/* ---- trayektoriya: (hədəf °, müddət s) seqmentləri, kosinus profili ---- */
typedef struct {
    double to, dur;
} seg_t;

static const seg_t TRAJ[] = {
    {0.0, 0.4},  {-4.0, 1.5}, {-4.0, 0.5}, {6.0, 2.0},  {6.0, 0.3}, {-3.0, 1.2},
    {2.0, 0.8},  {-5.0, 1.5}, {-5.0, 0.5}, {1.0, 1.2},  {-1.5, 0.9}, {0.0, 0.8}, {0.0, 1.0},
};
#define N_SEG     (sizeof TRAJ / sizeof TRAJ[0])
#define HOLD_LAST 1.0 /* son seqment: dayanma (yellənmə yoxlaması) */

static double traj_total(void)
{
    double t = 0.0;
    for (size_t i = 0; i < N_SEG; i++) {
        t += TRAJ[i].dur;
    }
    return t;
}

static double traj_at(double t) /* dərəcə */
{
    double from = 0.0;
    for (size_t i = 0; i < N_SEG; i++) {
        if (t <= TRAJ[i].dur) {
            const double s = 0.5 - 0.5 * cos(PI_D * t / TRAJ[i].dur);
            return from + (TRAJ[i].to - from) * s;
        }
        t -= TRAJ[i].dur;
        from = TRAJ[i].to;
    }
    return from;
}

/* ---- səs-küy: deterministik ---- */
static uint64_t rng = 0x2545F4914F6CDD1Dull;
static double   urand(void)
{
    rng ^= rng << 13;
    rng ^= rng >> 7;
    rng ^= rng << 17;
    return ((double)(rng >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}
static double gauss(double s)
{
    return s * sqrt(-2.0 * log(urand())) * cos(2.0 * PI_D * urand());
}
static uint16_t out_enc(double th, int32_t cpr)
{
    const double lsb = 2.0 * PI_D / (double)cpr;
    long         r   = (long)floor((th + gauss(0.01 * DEG)) / lsb + 0.5) % cpr;
    return (uint16_t)(r < 0 ? r + cpr : r);
}

/* ---- bir oynaq ---- */
typedef struct {
    bool   stepper;
    double JL, k, c, TcL, bL, tg, imax; /* DC yük modeli (0 = default) */
    double bl_plant, bl_cfg;            /* dərəcə                       */
    double kthr;                        /* A: "saxla" həddini süni olaraq bu qiymətlə başlat (0 = yox) */
} joint_t;

typedef struct {
    double rms, max, hold_max; /* dərəcə */
    bool   fault;
    bl_t   bl;
} res_t;

static res_t run(const joint_t *jd, bool comp)
{
    res_t r;
    memset(&r, 0, sizeof r);
    plant_t         pl;
    stepper_plant_t sp;
    mc_t            mc;
    sc_t            sc;
    int32_t         ocpr;

    if (!jd->stepper) {
        plant_default(&pl);
        pl.backlash = jd->bl_plant * DEG;
        if (jd->JL > 0.0) {
            pl.JL     = jd->JL;
            pl.k_gear = jd->k;
            pl.c_gear = jd->c;
            pl.Tc_L   = jd->TcL;
            pl.Ts_L   = 1.3 * jd->TcL;
            pl.b_L    = jd->bL;
        }
        pl.T_grav = jd->tg;
        mc_config_t cfg;
        mc_default_config(&cfg);
        cfg.R = (float)pl.R, cfg.L = (float)pl.L, cfg.Kt = (float)pl.Kt;
        cfg.J_motor = (float)pl.Jm, cfg.J_load = (float)pl.JL, cfg.gear_ratio = (float)pl.N;
        cfg.feedback = MC_FB_DUAL;
        cfg.backlash = comp ? (float)(jd->bl_cfg * DEG) : 0.0f;
        if (jd->imax > 0.0) {
            cfg.i_max  = (float)jd->imax;
            cfg.i_trip = (float)(2.0 * jd->imax);
        }
        mc_init(&mc, &cfg);
        mc.bl.keep_thr = (float)jd->kthr;
        ocpr = cfg.out_cpr;
        /* qravitasiya altında otur: motor tormozdadır */
        for (int s = 0; s < 100000; s++) {
            plant_step(&pl, 0.0, 1e-5);
            pl.w_m  = 0.0;
            pl.th_m = 0.0;
        }
        for (int k = 0; k < 200; k++) {
            if (mc_pos_tick_next(&mc)) {
                mc_output_encoder_update(&mc, out_enc(pl.th_L, ocpr), true);
            }
            (void)mc_isr(&mc, (uint16_t)plant_motor_count(&pl, cfg.motor_cpr), 0.0f, 24.0f);
        }
        mc_enable(&mc, MC_MODE_POSITION);
    } else {
        stepper_plant_default(&sp);
        sp.backlash = jd->bl_plant * DEG;
        sc_config_t cfg;
        sc_default_config(&cfg);
        cfg.steps_per_rev = 200;
        cfg.microsteps    = (int32_t)sp.microsteps;
        cfg.gear_ratio    = (float)sp.N;
        cfg.i_run         = (float)sp.I;
        cfg.feedback      = SC_FB_OPEN;
        cfg.backlash      = comp ? (float)(jd->bl_cfg * DEG) : 0.0f;
        sc_init(&sc, &cfg);
        ocpr = cfg.out_cpr;
        sc_enable(&sc);
    }

    /* master stream-i: başlanğıc = ölçülən mövqe (INFO), sonra hər 2 ms bir nöqtə */
    const double p0  = round((jd->stepper ? 0.0 : pl.th_L / DEG) * 100.0) / 100.0;
    const double T   = traj_total();
    const long   nst = (long)(T * 1e5);
    double       seg_s = p0, seg_v = 0.0, spd = p0, se = 0.0;
    long         ne    = 0;
    for (long s = 0; s < nst; s++) {
        if (s % 5 == 0) {
            const bool tick = jd->stepper ? sc_pos_tick_next(&sc) : mc_pos_tick_next(&mc);
            if (tick && !jd->stepper) {
                mc_output_encoder_update(&mc, out_enc(pl.th_L, ocpr), true);
            }
            if (tick) {
                const long ms = s / 100;
                if (ms % 2 == 0) {
                    const double tgt = p0 + round(traj_at((double)(ms + 2) * 1e-3) * 100.0) / 100.0;
                    seg_s            = spd;
                    seg_v            = (tgt - spd) / 0.002;
                }
                spd = seg_s + seg_v * (double)((ms % 2) + 1) * 1e-3;
                if (jd->stepper) {
                    sc_set_stream(&sc, (float)(spd * DEG), (float)(seg_v * DEG));
                } else {
                    mc_set_stream(&mc, (float)(spd * DEG), (float)(seg_v * DEG));
                }
                const double sp_now = jd->stepper ? (double)sc.sp_pos : (double)mc.sp_pos;
                const double th     = jd->stepper ? sp.th_L : pl.th_L;
                const double e      = fabs(th - sp_now) / DEG;
                if (ms > 50) {
                    se += e * e;
                    ne++;
                    r.max = fmax(r.max, e);
                    if ((double)ms * 1e-3 > T - HOLD_LAST + 0.3) {
                        r.hold_max = fmax(r.hold_max, e);
                    }
                }
            }
            if (jd->stepper) {
                sp.ustep   = sc_isr(&sc);
                sp.enabled = sc.enabled;
            } else {
                (void)mc_isr(&mc, (uint16_t)plant_motor_count(&pl, mc.cfg.motor_cpr), (float)(pl.i + gauss(0.01)),
                             24.0f);
                if (mc.fault) {
                    r.fault = true;
                    break;
                }
            }
        }
        if (jd->stepper) {
            stepper_plant_step(&sp, 1e-5);
        } else {
            plant_step(&pl, (double)mc.duty * pl.Vbus, 1e-5);
        }
    }
    r.rms = ne ? sqrt(se / (double)ne) : 0.0;
    r.bl  = jd->stepper ? sc.bl : mc.bl;
    return r;
}

static void report(const char *name, const res_t *a, const res_t *b)
{
    printf("    %-34s kompensasiya: rms %.3f° maks %.3f°%s | yox: rms %.3f° maks %.3f°%s\n", name, a->rms, a->max,
           a->fault ? " XƏTA" : "", b->rms, b->max, b->fault ? " XƏTA" : "");
    printf("    %-34s b̂ %.3f°, dönüş %u, öyrənmə %u, saxlama %u, geri alma %u, səhv saxlama %u, f̂ %.3f A, "
           "saxla həddi %.3f A, səhv çevirmə %u\n", "", (double)a->bl.b_est / DEG, a->bl.n_rev, a->bl.n_learn,
           a->bl.n_keep, a->bl.n_abort, a->bl.n_wrong_keep, (double)a->bl.fric, (double)a->bl.keep_thr,
           a->bl.n_wrong_flip);
}

/* ---- CAN parametrləri: node_hw (eyni virtual lövhə) üzərindən ---- */
static cp_frame_t last_tx;
static int        n_tx;
static void       cap_send(void *u, const cp_frame_t *f)
{
    (void)u;
    if (CP_ID_FUNC(f->id) == CP_FUNC_PRESP) { /* açılışdakı INFO və s. deyil */
        last_tx = *f;
        n_tx++;
    }
}

static bool param(nhw_t *n, bool write, uint8_t id, int32_t v, cp_presp_t *out)
{
    cp_frame_t f;
    cp_preq_t  p = {write, id, v};
    cp_enc_preq(&f, 1, &p);
    n_tx = 0;
    (void)nhw_rx_push(n, &f);
    for (int s = 0; s < 300 && n_tx == 0; s++) {
        nhw_phys_step(n);
    }
    return n_tx > 0 && cp_dec_presp(&last_tx, out);
}

static void test_params(void)
{
    printf("\n[9] CAN parametrləri CP_PAR_BACKLASH / CP_PAR_BL_LEARN (node_hw, J1)\n");
    static nhw_t n;
    nhw_init(&n, 0, &NHW_ARM[0], true, cap_send, NULL);
    cp_presp_t r;
    check(param(&n, false, CP_PAR_BACKLASH, 0, &r) && r.result == CP_OK && r.value == 100,
          "oxu: başlanğıc b̂ = reduktorun pasportu (1.00° = 100 cdeg)");
    check(param(&n, true, CP_PAR_BACKLASH, 80, &r) && r.result == CP_OK && r.value == 80,
          "yazı söndürülmüş oynaqda: 0.80°");
    check(param(&n, true, CP_PAR_BL_LEARN, 1001, &r) && r.result != CP_OK, "öyrənmə əmsalı > 1000‰ rədd edilir");
    check(param(&n, true, CP_PAR_BL_LEARN, 500, &r) && r.result == CP_OK && r.value == 500, "öyrənmə əmsalı 500‰");

    cp_frame_t f;
    cp_cmd_t   c = {CP_CMD_ENABLE, CP_MODE_POSITION, 0};
    cp_enc_cmd(&f, 1, &c);
    (void)nhw_rx_push(&n, &f);
    for (int s = 0; s < 300; s++) {
        nhw_phys_step(&n);
    }
    check(nhw_powered(&n), "ENABLE");
    check(param(&n, true, CP_PAR_BACKLASH, 120, &r) && r.result != CP_OK && r.value == 80,
          "işləyərkən yazı rədd edilir (motorun hədəfi sıçrayardı), dəyər dəyişmir");
    printf("    parametrlər: yoxlandı\n");
}

int main(void)
{
    printf("test_bl: reduktor boşluğunun kompensasiyası (firmware/backlash.c), %.1f s trayektoriya, 5 dönüş\n",
           traj_total());

    /* [1] yüngül yük, qravitasiya yoxdur: node_emu-dakı model */
    printf("\n[1] DC, ikili döngü, yüngül yük (0.01 kg·m²), boşluq 1°\n");
    const joint_t light = {.bl_plant = 1.0, .bl_cfg = 1.0};
    res_t         a     = run(&light, true), b = run(&light, false);
    report("yüngül", &a, &b);
    check(!a.fault && !b.fault, "xəta yoxdur");
    check(a.max < 0.3 * b.max, "maks xəta ən azı 3 dəfə kiçik");
    check(a.rms < 0.4 * b.rms, "rms xəta ən azı 2.5 dəfə kiçik");
    check(fabs((double)a.bl.b_est / DEG - 1.0) < 0.15, "b̂ həqiqi boşluğa yaxın (±15%)");

    /* [2] öyrənmə: səhv başlanğıc təxminlər */
    printf("\n[2] öyrənmə: pasportdakı boşluq səhvdir\n");
    const double cfgs[] = {0.5, 1.3};
    for (int i = 0; i < 2; i++) {
        const joint_t j  = {.bl_plant = 1.0, .bl_cfg = cfgs[i]};
        const res_t   rr = run(&j, true);
        printf("    başlanğıc %.2f° -> b̂ %.3f° (%u öyrənmə), xəta rms %.3f° maks %.3f°\n", cfgs[i],
               (double)rr.bl.b_est / DEG, rr.bl.n_learn, rr.rms, rr.max);
        check(!rr.fault && fabs((double)rr.bl.b_est / DEG - 1.0) < 0.2, "b̂ 1°-yə yığılır (±20%)");
        /* böyük təxmin ilk dönüşlərdə yükü (b̂ − b)/2 qədər itələyir (maks xəta böyükdür), sonra öyrənilir */
        check(rr.rms < 0.6 * b.rms, "səhv başlanğıcla da rms kompensasiyasızdan yaxşıdır");
    }

    /* [3] güclü qravitasiya, ağır yük: dişlilər həmişə bir tərəfdə */
    printf("\n[3] DC, ağır yük (1.2 kg·m²) + qravitasiya 20 Nm: dişlilər qaldıran tərəfdə qalır\n");
    const joint_t grav = {.JL = 1.2, .k = 20000, .c = 9, .TcL = 1.5, .bL = 1, .tg = 20, .imax = 8,
                          .bl_plant = 1.0, .bl_cfg = 1.0};
    a = run(&grav, true);
    b = run(&grav, false);
    report("qravitasiya", &a, &b);
    check(!a.fault && !b.fault, "xəta yoxdur");
    check(a.bl.n_keep >= 3, "dönüşlərdə ofset çevrilmir (yük cərəyandan görünür)");
    check((double)a.bl.b_est / DEG > 0.9, "b̂ 0-a getmir (öyrənmə yalnız tərəf dəyişəndə)");
    check(a.max < 1.5 * b.max + 0.05, "kompensasiya qravitasiyalı oynağı korlamır");

    /* [4] ağır yük, qravitasiya yoxdur (baza oynağı kimi): yellənmə olmamalıdır */
    printf("\n[4] DC, ağır yük (0.2 kg·m²), sürtünmə 1 Nm, qravitasiya yoxdur\n");
    const joint_t heavy = {.JL = 0.2, .k = 20000, .c = 6, .TcL = 1.0, .bL = 0.5, .imax = 4,
                           .bl_plant = 1.0, .bl_cfg = 1.0};
    a = run(&heavy, true);
    b = run(&heavy, false);
    report("ağır, üfüqi", &a, &b);
    check(!a.fault && !b.fault, "xəta yoxdur");
    check(a.max < 0.5 * b.max, "maks xəta ən azı 2 dəfə kiçik");
    check(a.hold_max < 0.1 && b.hold_max < 0.7, "son dayanmada yellənmə yoxdur (sürət döngüsünün anti-windup-ı)");
    printf("    son dayanma: maks %.3f° (kompensasiya), %.3f° (yox)\n", a.hold_max, b.hold_max);

    /* [5] step motor, açıq döngü: öyrənmə yoxdur, b̂ = pasport */
    printf("\n[5] step motor, açıq döngü (J5 kimi), boşluq 0.5°\n");
    const joint_t st = {.stepper = true, .bl_plant = 0.5, .bl_cfg = 0.5};
    a = run(&st, true);
    b = run(&st, false);
    report("step açıq", &a, &b);
    check(a.max < 0.6 * b.max, "maks xəta kiçilir");
    check(a.bl.n_learn == 0 && fabs((double)a.bl.b_est / DEG - 0.5) < 1e-4, "açıq döngüdə öyrənmə yoxdur");

    /* [6] zəif qravitasiya (bilək J4 kimi): yük sürtünmədən böyükdür, amma cərəyanda motorun öz sürtünməsi ilə
     * eyni səviyyədədir. Sabit hədd həmişə çevirir, yoxlama geri alır */
    printf("\n[6] DC, bilək kimi: yük 0.02 kg·m², qravitasiya 0.5 Nm, sürtünmə 0.3 Nm\n");
    const joint_t wrist = {.JL = 0.02, .k = 5000, .c = 1, .TcL = 0.3, .bL = 0.05, .tg = 0.5, .imax = 3,
                           .bl_plant = 1.0, .bl_cfg = 1.0};
    a = run(&wrist, true);
    b = run(&wrist, false);
    report("bilək", &a, &b);
    check(!a.fault && !b.fault, "xəta yoxdur");
    check(a.max < 0.3, "səhv çevirmələr yükü atmır (yoxlama + yavaş başlanğıc; əvvəl 1.4°)");
    check(a.bl.n_abort >= 1 && a.bl.keep_thr > 0.0f && a.bl.n_keep >= 2,
          "geri alma \"saxla\" həddini öyrədir, sonrakı dönüşlərdə ofset çevrilmir");
    check((double)a.bl.b_est / DEG > 0.9, "b̂ 0-a getmir");

    /* [7] səhv öyrənilmiş hədd özünü düzəldir: yük (0.1 A) sürtünmədən (0.2 A) kiçikdir, dişlilər hər dönüşdə
     * keçir, amma hədd süni olaraq 0.05 A-dan başlayır: "saxla" səhvdir, m bunu göstərir və hədd qalxır */
    printf("\n[7] səhv hədd: qravitasiya 0.5 Nm < sürtünmə 1 Nm, \"saxla\" həddi 0.05 A-dan başlayır\n");
    const joint_t fr  = {.JL = 0.02, .k = 5000, .c = 1, .TcL = 1.0, .bL = 0.05, .tg = 0.5, .imax = 3,
                         .bl_plant = 1.0, .bl_cfg = 1.0};
    joint_t       frw = fr;
    frw.kthr          = 0.05;
    const res_t a7 = run(&frw, true), c7 = run(&fr, true);
    b = run(&fr, false);
    report("səhv hədd", &a7, &b);
    printf("    %-34s düzgün başlanğıcla: rms %.3f° maks %.3f°\n", "", c7.rms, c7.max);
    check(!a7.fault, "xəta yoxdur");
    check(a7.bl.n_wrong_keep >= 1 && a7.bl.keep_thr == 0.0f, "səhv saxlama aşkar edilir, öyrənilmiş hədd silinir");
    check(a7.rms < 0.6 * b.rms, "nəticədə kompensasiya yenə də işləyir");

    /* [8] çiyin (J2) kimi: ağır yük, qravitasiya 8.5 Nm (1.7 A) ehtiyatlı həddin (1.5·f̂ + 0.15·i_max ≈ 1.8 A)
     * altındadır. Dayanmadakı cərəyan (1.5 A > 2.5·f̂) həddi əvvəlcədən öyrədir; olmasaydı, çevirmə səhv olardı,
     * ağır yük motorun ardınca yavaş düşür (yoxlama gec tutur, 1° xəta) */
    printf("\n[8] DC, çiyin kimi: yük 1.0 kg·m², qravitasiya 8.5 Nm, sürtünmə 1.5 Nm, i_max 8 A\n");
    const joint_t sh = {.JL = 1.0, .k = 20000, .c = 9, .TcL = 1.5, .bL = 1, .tg = 8.5, .imax = 8,
                        .bl_plant = 1.0, .bl_cfg = 1.0};
    a = run(&sh, true);
    b = run(&sh, false);
    report("çiyin", &a, &b);
    check(!a.fault && !b.fault, "xəta yoxdur");
    check(a.max < 1.3 * b.max + 0.03, "kompensasiya qravitasiyalı oynağı korlamır");
    check((double)a.bl.b_est / DEG > 0.9, "b̂ 0-a getmir");

    test_params();

    printf("\n%d keçdi, %d uğursuz\n", n_pass, n_fail);
    return n_fail ? 1 : 0;
}
