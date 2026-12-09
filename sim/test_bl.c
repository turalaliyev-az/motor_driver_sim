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
static cp_frame_t last_tx, last_ack;
static int        n_tx, n_ack;
static void       cap_send(void *u, const cp_frame_t *f)
{
    (void)u;
    if (CP_ID_FUNC(f->id) == CP_FUNC_PRESP) { /* açılışdakı INFO və s. deyil */
        last_tx = *f;
        n_tx++;
    } else if (CP_ID_FUNC(f->id) == CP_FUNC_ACK) {
        last_ack = *f;
        n_ack++;
    }
}

static bool param(nhw_t *n, bool write, uint8_t id, int32_t v, cp_presp_t *out)
{
    cp_frame_t f;
    cp_preq_t  p = {write, id, v};
    cp_enc_preq(&f, nhw_node_id(n), &p);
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

static void run_ms(nhw_t *n, int ms)
{
    for (int s = 0; s < ms * 100; s++) {
        nhw_phys_step(n);
    }
}

/* komanda göndər, ACK-a qədər keçən ms-i qaytar (-1 = ACK yoxdur); nəticə *res-də */
static int cmd_ms(nhw_t *n, uint8_t op, int limit_ms, uint8_t *res)
{
    cp_frame_t     f;
    const cp_cmd_t c = {op, CP_MODE_POSITION, 0};
    cp_enc_cmd(&f, nhw_node_id(n), &c);
    n_ack = 0;
    (void)nhw_rx_push(n, &f);
    for (int ms = 1; ms <= limit_ms; ms++) {
        run_ms(n, 1);
        cp_ack_t a;
        if (n_ack > 0 && cp_dec_ack(&last_ack, &a) && a.op == op) {
            *res = a.result;
            return ms;
        }
    }
    return -1;
}

static void test_board(void)
{
    printf("\n[10] virtual lövhə = STM32-nin firmware qatları (node_hw + node_sys): tormoz, qorumalar, SAVE/REBOOT\n");
    static nhw_t n;
    uint8_t      res = 0xFF;
    cp_presp_t   r;
    nhw_init(&n, 1, &NHW_ARM[1], true, cap_send, NULL); /* J2, node 2 */
    n.brake = true;
    nhw_reconfigure(&n, 0.0f, true); /* tormoz açılışda oxunur */
    run_ms(&n, 5);

    int t = cmd_ms(&n, CP_CMD_ENABLE, 100, &res);
    check(t >= 30 && t <= 33 && res == CP_OK, "ENABLE: ACK tormoz açılandan sonra (30 ms), əvvəl yox");
    check(nhw_powered(&n) && nsys_brake_release(&n.ns), "aktiv, tormoz açıq");

    t = cmd_ms(&n, CP_CMD_DISABLE, 10, &res);
    run_ms(&n, 10);
    check(t >= 0 && res == CP_OK && nhw_powered(&n) && !nsys_brake_release(&n.ns),
          "DISABLE: tormoz bağlanır, motor hələ yükü saxlayır");
    run_ms(&n, 45);
    check(!nhw_powered(&n), "50 ms sonra motor söndürülür");

    (void)cmd_ms(&n, CP_CMD_ENABLE, 100, &res);
    n.temp_c = 85.0;
    run_ms(&n, 3);
    check(!nhw_powered(&n) && !nsys_brake_release(&n.ns) && (nhw_state(&n) & CP_ST_FAULT) &&
              (n.mc.fault & MC_FAULT_OVERTEMP),
          "temperatur 85 °C > 80: OVERTEMP, dərhal söndür və tormozla");
    n.temp_c = 75.0;
    (void)cmd_ms(&n, CP_CMD_CLEAR_FAULT, 10, &res);
    run_ms(&n, 2);
    check((n.mc.fault & MC_FAULT_OVERTEMP) != 0u, "75 °C: histerezis (70 °C-dən aşağı düşməyib), xəta qalır");
    n.temp_c = 65.0;
    (void)cmd_ms(&n, CP_CMD_CLEAR_FAULT, 10, &res);
    run_ms(&n, 2);
    check(n.mc.fault == 0u, "65 °C: CLEAR_FAULT qəbul olunur");

    n.drv_fault = true;
    run_ms(&n, 2);
    check((n.mc.fault & MC_FAULT_DRIVER) != 0u, "gate driver nFAULT: DRIVER xətası");
    n.drv_fault = false;
    (void)cmd_ms(&n, CP_CMD_CLEAR_FAULT, 10, &res);
    run_ms(&n, 2);

    check(param(&n, true, CP_PAR_I_MAX, 2500, &r) && r.result == CP_OK, "I_MAX = 2.5 A");
    check(cmd_ms(&n, CP_CMD_SAVE, 50, &res) >= 0 && res == CP_OK && n.ps.n_write == 1u, "SAVE: flash-a bir qeyd");
    const unsigned boots = n.n_boot;
    check(cmd_ms(&n, CP_CMD_REBOOT, 10, &res) >= 0 && res == CP_OK, "REBOOT: ACK");
    run_ms(&n, 25);
    check(n.n_boot == boots + 1u, "20 ms sonra firmware yenidən qalxdı");
    check(param(&n, false, CP_PAR_I_MAX, 0, &r) && r.value == 2500, "I_MAX flash-dan bərpa olundu");
    check(param(&n, false, CP_PAR_RESET_CAUSE, 0, &r) && r.value == (int32_t)CP_RST_SOFTWARE, "RESET_CAUSE = SOFTWARE");
    check(param(&n, true, CP_PAR_NODE_ID, 12, &r) && r.result == CP_OK && nhw_node_id(&n) == 2u,
          "NODE_ID = 12 yazıldı, amma SAVE + REBOOT-a qədər köhnə ID");
    (void)cmd_ms(&n, CP_CMD_SAVE, 50, &res);
    (void)cmd_ms(&n, CP_CMD_REBOOT, 10, &res);
    run_ms(&n, 25);
    check(nhw_node_id(&n) == 12u, "REBOOT-dan sonra node 12");
    printf("    virtual lövhə: yoxlandı\n");
}

/* ID_STATE-i oxu: vəziyyət, xəta, irəliləyiş */
static uint32_t id_state(nhw_t *n)
{
    cp_presp_t r;
    return param(n, false, CP_PAR_ID_STATE, 0, &r) && r.result == CP_OK ? (uint32_t)r.value : 0xFFFFFFFFu;
}

static int32_t pval(nhw_t *n, uint8_t id)
{
    cp_presp_t r;
    return param(n, false, id, 0, &r) && r.result == CP_OK ? r.value : INT32_MIN;
}

static bool near_rel(double got, double want, double tol)
{
    return fabs(got - want) <= tol * fabs(want);
}

static void test_ident_bus(void)
{
    printf("\n[11] CP_CMD_IDENT: identifikasiya CAN üzərindən (node_hw + node_sys, tormozlu J1)\n");
    static nhw_t n;
    uint8_t      res = 0xFF;
    cp_presp_t   r;
    nhw_init(&n, 0, &NHW_ARM[0], true, cap_send, NULL);
    n.brake = true;
    nhw_reconfigure(&n, 0.0f, true);
    run_ms(&n, 5);

    check((id_state(&n) & 0xFFu) == CP_ID_IDLE, "açılışda ID_STATE = IDLE");
    int t = cmd_ms(&n, CP_CMD_IDENT, 5, &res);
    check(t >= 0 && res == CP_OK, "IDENT: ACK OK dərhal (tormoz açılır)");
    check(nsys_brake_release(&n.ns) && n.ns.st == NS_ID_PREP && (id_state(&n) & 0xFFu) == CP_ID_RUNNING,
          "tormoz açılır; nüvə hələ başlamayıb, amma ID_STATE artıq RUNNING (köhnə nəticə görünmür)");
    run_ms(&n, 35);
    check(n.ns.st == NS_IDENT && n.mc.mode == MC_MODE_IDENT, "30 ms sonra nüvədə identifikasiya başladı");
    check(cmd_ms(&n, CP_CMD_ENABLE, 5, &res) >= 0 && res == CP_ERR_STATE, "identifikasiya gedərkən ENABLE rədd edilir");
    check(cmd_ms(&n, CP_CMD_SAVE, 5, &res) >= 0 && res == CP_ERR_STATE, "… SAVE də");
    check(param(&n, true, CP_PAR_ID_VOLT, 3000, &r) && r.result != CP_OK, "… ID_VOLT yazısı da");
    check(param(&n, true, CP_PAR_R, 2500, &r) && r.result != CP_OK, "… motor modelinin parametrləri də");

    int ms = 0;
    while ((id_state(&n) & 0xFFu) == CP_ID_RUNNING && ms < 8000) {
        run_ms(&n, 20);
        ms += 20;
    }
    const uint32_t st = id_state(&n);
    printf("    %.2f s, ID_STATE 0x%06X\n", ms * 1e-3, (unsigned)st);
    check((st & 0xFFu) == CP_ID_DONE && ((st >> 16) & 0xFFu) == 100u, "bitdi: DONE, 100%");
    check(!nhw_powered(&n) && !nsys_brake_release(&n.ns) && n.ns.st == NS_OFF, "bitəndə: söndürülüb, tormoz bağlı");

    const plant_t *p  = &n.pl;
    const double   R  = pval(&n, CP_PAR_ID_R) * 1e-3, L = pval(&n, CP_PAR_ID_L) * 1e-6;
    const double   Kt = pval(&n, CP_PAR_ID_KT) * 1e-6, J = pval(&n, CP_PAR_ID_J) * 1e-9;
    const double   Tc = pval(&n, CP_PAR_ID_TC) * 1e-6, N = pval(&n, CP_PAR_ID_GEAR) * 1e-3;
    const double   bl = pval(&n, CP_PAR_ID_BACKLASH) * 0.01;
    printf("    R %.3f Ω  L %.3f mH  Kt %.4f  J %.3e  Tc %.4f  N %.2f  boşluq %.2f°  dir %d/%d\n", R, L * 1e3, Kt, J,
           Tc, N, bl, pval(&n, CP_PAR_ID_MOTOR_DIR), pval(&n, CP_PAR_ID_OUT_DIR));
    check(near_rel(R, p->R, 0.05) && near_rel(L, p->L, 0.10) && near_rel(Kt, p->Kt, 0.03),
          "R, L, Kt modelə uyğundur (5%, 10%, 3%)");
    check(near_rel(J, p->Jm + p->JL / (p->N * p->N), 0.10) && near_rel(Tc, p->Tc_m + p->Tc_L / p->N, 0.15),
          "J, Tc (motor valında) modelə uyğundur (10%, 15%)");
    check(near_rel(N, p->N, 0.01) && near_rel(bl, (p->backlash + 2.0 * p->Tc_L / p->k_gear) / DEG, 0.10),
          "reduksiya və boşluq çıxış encoderindən (1%, 10%)");
    check(pval(&n, CP_PAR_ID_MOTOR_DIR) == 1 && pval(&n, CP_PAR_ID_OUT_DIR) == 1, "istiqamətlər +1/+1");

    /* ESTOP ortada: dayanır, tormoz bağlanır */
    (void)cmd_ms(&n, CP_CMD_IDENT, 5, &res);
    run_ms(&n, 300);
    cp_frame_t f;
    cp_enc_estop(&f, CP_ESTOP_HOLD);
    (void)nhw_rx_push(&n, &f);
    run_ms(&n, 3);
    const uint32_t se = id_state(&n);
    check((se & 0xFFu) == CP_ID_FAILED && ((se >> 8) & 0xFFu) == CP_IDE_ABORT && !nhw_powered(&n) &&
              !nsys_brake_release(&n.ns),
          "ESTOP (HOLD) identifikasiyanı dayandırır: FAILED/ABORT, söndürülüb, tormoz bağlı");
    (void)cmd_ms(&n, CP_CMD_IDENT, 5, &res);
    run_ms(&n, 100);
    check(cmd_ms(&n, CP_CMD_DISABLE, 5, &res) >= 0 && res == CP_OK && !nhw_powered(&n) &&
              ((id_state(&n) >> 8) & 0xFFu) == CP_IDE_ABORT,
          "DISABLE də dayandırır");
    n.drv_fault = true;
    run_ms(&n, 2);
    check(cmd_ms(&n, CP_CMD_IDENT, 5, &res) >= 0 && res == CP_ERR_FAULT, "xəta varkən IDENT → ERR_FAULT");
    n.drv_fault = false;
    (void)cmd_ms(&n, CP_CMD_CLEAR_FAULT, 5, &res);

    static nhw_t sn;
    nhw_init(&sn, 4, &NHW_ARM[4], true, cap_send, NULL); /* J5: step */
    run_ms(&sn, 5);
    check(cmd_ms(&sn, CP_CMD_IDENT, 5, &res) >= 0 && res == CP_ERR_UNSUPPORTED, "step node: IDENT → UNSUPPORTED");
    printf("    identifikasiya CAN üzərindən: yoxlandı\n");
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
    test_board();
    test_ident_bus();

    printf("\n%d keçdi, %d uğursuz\n", n_pass, n_fail);
    return n_fail ? 1 : 0;
}
