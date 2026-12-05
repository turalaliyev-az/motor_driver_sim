/*
 * node_emu — 6 virtual oynaq node-u, REAL VAXTDA, real CAN interfeysi üzərində.
 *
 * Hər node-un içində STM32-də işləyəcək eyni firmware kodu var (can_node + axis_* +
 * motor_ctrl / stepper_ctrl), motorun özü isə fizika modelidir (sim/plant.c,
 * sim/stepper_plant.c). Xaricdən baxanda bu proses CAN bus-a qoşulmuş 6 sürücü
 * lövhəsi kimi görünür: master (ROS 2 / ESP32) onu real robotdan ayırd etmir.
 *
 *   node_emu [-i udp|vcan0|can0] [-d DROP] [-g] [-q]
 *     -i  CAN interfeysi (default: udp)
 *     -d  hər node-da qəbul edilən çərçivənin atılma ehtimalı (stress testi, default 0)
 *     -g  7-ci node: tutucu (step motor + T8 vint, açıq döngü)
 *     -q  hər saniyə vəziyyət sətrini çap etmə
 *
 * J1..J4: DC + ikili döngü, J5: step açıq döngü, J6: step + çıxış encoderi
 * (sim/bus_sim.c ilə eyni). Hamısı 0°-dən başlayır; qravitasiya hələ yoxdur.
 * J7 (tutucu): eyni stepper firmware-i, reduktorsuz, vint addımı 8 mm/dövr — node xətti
 * oxdan xəbərsizdir, sadəcə motor valının bucağını (cdeg) izləyir; metrə çevirmə masterdədir.
 * Barmaqların əşyaya toxunması burada modelləşdirilməyib (ROS tərəfindəki səhnə simulyatoru).
 */
#define _GNU_SOURCE
#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "axis_dc.h"
#include "axis_stepper.h"
#include "can_node.h"
#include "canif.h"
#include "canproto.h"
#include "motor_ctrl.h"
#include "plant.h"
#include "stepper_ctrl.h"
#include "stepper_plant.h"

#define PI_D      3.14159265358979323846
#define DEG       (PI_D / 180.0)
#define DT        1e-5 /* fizika addımı, s */
#define STEPS_MS  100  /* 1 ms = 100 addım */
#define OUT_NOISE (0.01 * DEG)
#define I_NOISE   0.01
#define RXQ       128

enum { K_DC, K_ST, K_GRIP };

typedef struct {
    int         kind;
    int         fb;
    const char *name;
} jdef_t;

static const jdef_t JD[] = {
    {K_DC, MC_FB_DUAL, "J1 DC"},           {K_DC, MC_FB_DUAL, "J2 DC"},
    {K_DC, MC_FB_DUAL, "J3 DC"},           {K_DC, MC_FB_DUAL, "J4 DC"},
    {K_ST, SC_FB_OPEN, "J5 step (açıq)"}, {K_ST, SC_FB_DUAL, "J6 step+enc"},
    {K_GRIP, SC_FB_OPEN, "J7 tutucu"},
};
#define NJ_MAX ((int)(sizeof JD / sizeof JD[0]))
static int NJ = NJ_MAX - 1; /* -g ilə 7 */

typedef struct {
    int      kind;
    unsigned off;
    plant_t  pl;
    mc_t     mc;
    double   V;
    stepper_plant_t sp;
    sc_t            sc;
    cn_axis_t  axis;
    cn_node_t  node;
    cp_frame_t rx[RXQ];
    unsigned   rx_h, rx_t;
} jnode_t;

static jnode_t  J[NJ_MAX];
static canif_t *CI;
static double   P_DROP;
static unsigned long n_tx, n_tx_err, n_rx, n_drop, n_rx_ovf;
static volatile sig_atomic_t g_stop;

/* --- səs-küy (bus_sim.c ilə eyni) --- */
static uint64_t rng_state = 0x9E3779B97F4A7C15ull;
static double   urand(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return ((double)(rng_state >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}
static double gauss(double s)
{
    return s * sqrt(-2.0 * log(urand())) * cos(2.0 * PI_D * urand());
}
static uint16_t out_encoder_raw(double th, int32_t cpr)
{
    const double lsb = 2.0 * PI_D / (double)cpr;
    long         r   = (long)floor((th + gauss(OUT_NOISE)) / lsb + 0.5) % cpr;
    return (uint16_t)(r < 0 ? r + cpr : r);
}

/* --- CAN --- */
static void node_send(void *u, const cp_frame_t *f)
{
    (void)u;
    if (canif_send(CI, f) == 0) {
        n_tx++;
    } else {
        n_tx_err++;
    }
}

static void dispatch(const cp_frame_t *f)
{
    n_rx++;
    for (int j = 0; j < NJ; j++) {
        jnode_t *n = &J[j];
        if (P_DROP > 0.0 && urand() < P_DROP) {
            n_drop++;
            continue;
        }
        const unsigned nx = (n->rx_h + 1u) % RXQ;
        if (nx == n->rx_t) {
            n_rx_ovf++;
            continue;
        }
        n->rx[n->rx_h] = *f;
        n->rx_h        = nx;
    }
}

static void rx_drain(jnode_t *n)
{
    while (n->rx_t != n->rx_h) {
        cn_rx(&n->node, &n->rx[n->rx_t]);
        n->rx_t = (n->rx_t + 1u) % RXQ;
    }
}

/* --- node-lar --- */
static void setup(void)
{
    for (int j = 0; j < NJ; j++) {
        jnode_t *n = &J[j];
        n->kind    = JD[j].kind;
        n->off     = (unsigned)(7 * j + 3);
        if (n->kind == K_DC) {
            plant_default(&n->pl);
            mc_config_t cfg;
            mc_default_config(&cfg);
            cfg.R          = (float)n->pl.R;
            cfg.L          = (float)n->pl.L;
            cfg.Kt         = (float)n->pl.Kt;
            cfg.J_motor    = (float)n->pl.Jm;
            cfg.J_load     = (float)n->pl.JL;
            cfg.gear_ratio = (float)n->pl.N;
            cfg.feedback   = (mc_feedback_t)JD[j].fb;
            mc_init(&n->mc, &cfg);
            axis_dc_bind(&n->axis, &n->mc);
        } else {
            stepper_plant_default(&n->sp);
            if (n->kind == K_GRIP) {
                /* NEMA17 birbaşa T8 vintə (8 mm/dövr): yük = barmaq arabaları, kiçik ətalət,
                 * vint-qayka sürtünməsi; boşluq 0.2° ≈ 4 µm barmaq yolu */
                n->sp.N        = 1.0;
                n->sp.backlash = 0.2 * DEG;
                n->sp.JL       = 2e-5;
                n->sp.Tc_L     = 0.02;
                n->sp.Ts_L     = 0.03;
                n->sp.b_L      = 1e-4;
            }
            sc_config_t cfg;
            sc_default_config(&cfg);
            cfg.steps_per_rev = 200;
            cfg.microsteps    = (int32_t)n->sp.microsteps;
            cfg.gear_ratio    = (float)n->sp.N;
            cfg.i_run         = (float)n->sp.I;
            cfg.vel_max       = (float)(720.0 * DEG);
            cfg.feedback      = (sc_feedback_t)JD[j].fb;
            if (n->kind == K_GRIP) {
                cfg.vel_max = (float)(1800.0 * DEG); /* 40 mm/s */
                cfg.pos_min = (float)(-90.0 * DEG);  /* -2 mm  */
                cfg.pos_max = (float)(1890.0 * DEG); /* 42 mm  */
            }
            sc_init(&n->sc, &cfg);
            axis_stepper_bind(&n->axis, &n->sc);
        }
        cn_init(&n->node, (uint8_t)(j + 1), &n->axis, node_send, NULL);
    }
}

static void node_isr(jnode_t *n)
{
    if (n->kind == K_DC) {
        if (mc_pos_tick_next(&n->mc)) {
            mc_output_encoder_update(&n->mc, out_encoder_raw(n->pl.th_L, n->mc.cfg.out_cpr), true);
            rx_drain(n);
            cn_tick_1ms(&n->node);
        }
        const uint16_t enc  = (uint16_t)plant_motor_count(&n->pl, n->mc.cfg.motor_cpr);
        const float    duty = mc_isr(&n->mc, enc, (float)(n->pl.i + gauss(I_NOISE)), (float)n->pl.Vbus);
        n->V                = (double)duty * n->pl.Vbus;
    } else {
        if (sc_pos_tick_next(&n->sc)) {
            if (n->sc.cfg.feedback == SC_FB_DUAL) {
                sc_output_encoder_update(&n->sc, out_encoder_raw(n->sp.th_L, n->sc.cfg.out_cpr), true);
            }
            rx_drain(n);
            cn_tick_1ms(&n->node);
        }
        n->sp.ustep   = sc_isr(&n->sc);
        n->sp.enabled = n->sc.enabled;
    }
}

static double actual_deg(const jnode_t *n)
{
    return (n->kind == K_DC ? n->pl.th_L : n->sp.th_L) / DEG;
}

static void print_status(double t, unsigned long overruns)
{
    printf("[node_emu %7.1f s]", t);
    for (int j = 0; j < NJ; j++) {
        const uint8_t s = cn_state(&J[j].node);
        const char   *st = (s & CP_ST_FAULT)       ? "FLT"
                           : (s & CP_ST_TIMEOUT)   ? "T/O"
                           : (s & CP_ST_REJECTED)  ? "REJ"
                           : (s & CP_ST_STREAMING) ? "STR"
                           : (s & CP_ST_ENABLED)   ? "EN "
                                                   : "off";
        if (J[j].kind == K_GRIP) {
            printf("  J%d %6.2f mm %s", j + 1, actual_deg(&J[j]) / 360.0 * 8.0, st);
        } else {
            printf("  J%d %8.2f° %s", j + 1, actual_deg(&J[j]), st);
        }
    }
    printf("  | rx %lu tx %lu", n_rx, n_tx);
    if (n_drop || n_tx_err || n_rx_ovf || overruns) {
        printf(" atıldı %lu tx_xəta %lu ovf %lu gecikmə %lu", n_drop, n_tx_err, n_rx_ovf, overruns);
    }
    printf("\n");
    fflush(stdout);
}

static void on_signal(int s)
{
    (void)s;
    g_stop = 1;
}

static void ts_add_ns(struct timespec *t, long ns)
{
    t->tv_nsec += ns;
    while (t->tv_nsec >= 1000000000L) {
        t->tv_nsec -= 1000000000L;
        t->tv_sec++;
    }
}

static double ts_diff(const struct timespec *a, const struct timespec *b)
{
    return (double)(a->tv_sec - b->tv_sec) + (double)(a->tv_nsec - b->tv_nsec) * 1e-9;
}

int main(int argc, char **argv)
{
    const char *ifname = "udp";
    int         quiet  = 0;
    int         opt;
    while ((opt = getopt(argc, argv, "i:d:gqh")) != -1) {
        switch (opt) {
        case 'i': ifname = optarg; break;
        case 'd': P_DROP = atof(optarg); break;
        case 'g': NJ = NJ_MAX; break;
        case 'q': quiet = 1; break;
        default:
            fprintf(stderr, "istifadə: %s [-i udp|vcan0|can0] [-d DROP] [-g] [-q]\n", argv[0]);
            return opt == 'h' ? 0 : 2;
        }
    }
    /* ros2 launch --ros-args əlavə edə bilər: getopt bunları onsuz da keçir */

    char err[160];
    CI = canif_open(ifname, err, sizeof err);
    if (CI == NULL) {
        fprintf(stderr, "node_emu: CAN interfeysi açılmadı (%s)\n", err);
        if (strncmp(ifname, "udp", 3) != 0) {
            fprintf(stderr, "  vcan üçün: tools/can_up.sh vcan0   və ya test üçün: -i udp\n");
        }
        return 1;
    }
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    setup();
    printf("node_emu: %d node, CAN: %s (%s), fizika %.0f kHz, firmware ISR 20 kHz, real vaxt\n", NJ, ifname,
           canif_kind(CI), 1e-3 / DT);
    if (P_DROP > 0.0) {
        printf("node_emu: stress testi: hər node qəbul etdiyi çərçivələrin %.1f%%-ni atır\n", P_DROP * 100.0);
    }
    fflush(stdout);

    struct timespec t0, next, now;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    next                    = t0;
    unsigned long k         = 0;
    unsigned long overruns  = 0;
    unsigned long ms        = 0;

    while (!g_stop) {
        cp_frame_t f;
        while (canif_recv(CI, &f, 0) == 1) {
            dispatch(&f);
        }
        for (int s = 0; s < STEPS_MS; s++, k++) {
            for (int j = 0; j < NJ; j++) {
                jnode_t *n = &J[j];
                if (k >= n->off && (k - n->off) % 5u == 0u) {
                    node_isr(n);
                }
                if (n->kind == K_DC) {
                    plant_step(&n->pl, n->V, DT);
                } else {
                    stepper_plant_step(&n->sp, DT);
                }
            }
        }
        ms++;
        if (!quiet && ms % 1000u == 0u) {
            print_status((double)ms * 1e-3, overruns);
        }

        ts_add_ns(&next, 1000000L);
        clock_gettime(CLOCK_MONOTONIC, &now);
        if (ts_diff(&now, &next) > 0.05) { /* 50 ms geri qaldıq: vaxtı sinxronla */
            next = now;
            overruns++;
        }
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL) == EINTR && !g_stop) {
        }
    }
    printf("node_emu: dayandı (rx %lu, tx %lu)\n", n_rx, n_tx);
    canif_close(CI);
    return 0;
}
