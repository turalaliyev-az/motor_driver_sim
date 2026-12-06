/*
 * master_demo — ROS-suz master: real CAN interfeysi üzərindən node-ları işə salır və
 * bus_sim.c-dəki hərəkətləri real vaxtda göndərir. ESP32 master proqramı üçün nümunədir
 * və node_emu (və ya real sürücülər) üçün sürətli yoxlamadır.
 *
 *   master_demo [-i udp|vcan0|can0] [-c [-o DIR]]
 *     -c  Kartezian rejim: alət SE(3) geodezikləri boyunca hərəkət edir (firmware/kin/cart.c).
 *         Proqram: host/cart_program.h (düz xətlər, yerində fırlanma, vint hərəkəti).
 *         Oynaq hədəfləri hər 2 ms-də Lie qrupu servosu ilə hesablanır və adi STREAM ilə gedir:
 *         node-lar və CAN protokolu dəyişmir.
 *     -o  qeydi DIR/cart_run.csv və DIR/cart_summary.json-a yaz (sim/make_cart_viewer.py üçün)
 *
 * Xəta yalnız node-ların STATUS-da bildirdiyi mövqeyə görə ölçülür (0.01° addımla):
 * real robotda da master-in gördüyü budur. Kartezian rejimdə TCP pozası bu mövqelərdən FK ilə hesablanır.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "arm_model.h"
#include "can_master.h"
#include "canif.h"
#include "cart.h"
#include "cart_program.h"

#define NJ         6
#define PERIOD_MS  2u
#define STATUS_DIV 2
#define SEG_LEN    1.0
#define T_MOVE0    0.3 /* hazır olandan sonra */
#define T_END      4.8
#define PI_D       3.14159265358979323846
#define CDEG_RAD   (18000.0 / PI_D) /* cdeg / rad */

static const double W[NJ][3] = {
    {60.0, -30.0, 40.0}, {-45.0, 20.0, -60.0}, {90.0, 0.0, 80.0},
    {30.0, 29.5, 0.0},   {180.0, -90.0, 90.0}, {400.0, 250.0, 600.0},
};
static const double SEG_T0[3]  = {0.0, 1.5, 3.0}; /* T_MOVE0-dan sonra */
static const double HOLD[2][2] = {{1.2, 1.5}, {2.7, 3.0}};

static canif_t        *CI;
static cm_master_t     M;
static struct timespec NEXT;
static double      Q0[NJ]; /* başlanğıc mövqe (INFO), dərəcə */

static void send_cb(void *u, const cp_frame_t *f)
{
    (void)u;
    (void)canif_send(CI, f);
}

static double min_jerk(double s)
{
    return s * s * s * (10.0 - 15.0 * s + 6.0 * s * s);
}

static double traj(int j, double t)
{
    double q = Q0[j];
    for (int s = 0; s < 3; s++) {
        const double from = (s == 0) ? Q0[j] : W[j][s - 1];
        if (t >= SEG_T0[s]) {
            double tau = (t - SEG_T0[s]) / SEG_LEN;
            q          = from + (W[j][s] - from) * min_jerk(tau > 1.0 ? 1.0 : tau);
        }
    }
    return q;
}

static void ts_add_ms(struct timespec *t)
{
    t->tv_nsec += 1000000L;
    if (t->tv_nsec >= 1000000000L) {
        t->tv_nsec -= 1000000000L;
        t->tv_sec++;
    }
}

static void tick(struct timespec *next)
{
    cp_frame_t f;
    while (canif_recv(CI, &f, 0) == 1) {
        cm_rx(&M, &f);
    }
    cm_tick_1ms(&M);
    ts_add_ms(next);
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, next, NULL) == EINTR) {
    }
}

/* İşə salma: INFO -> STATUS_DIV -> ENABLE (bus_sim.c master_1ms ilə eyni) */
static int startup(const char *ifname)
{
    int      stage[NJ] = {0};
    uint32_t last_req[NJ];
    memset(last_req, 0, sizeof last_req);
    int ready = 0;
    while (ready < NJ) {
        if (M.ms > 3000u) {
            fprintf(stderr, "master_demo: 3 s-də hazır olmadı:");
            for (int j = 0; j < NJ; j++) {
                if (stage[j] < 5) {
                    fprintf(stderr, " J%d(mərhələ %d)", j + 1, stage[j]);
                }
            }
            fprintf(stderr, "\n  node_emu işləyirmi? Eyni interfeys (-i %s)?\n", ifname);
            return 1;
        }
        ready = 0;
        for (int j = 0; j < NJ; j++) {
            const uint8_t node = (uint8_t)(j + 1);
            cm_joint_t   *mj   = cm_joint(&M, node);
            switch (stage[j]) {
            case 0:
                if (mj->present) {
                    stage[j] = 1;
                } else if (!cm_busy(&M, node) && M.ms - last_req[j] >= 20u) {
                    const cp_cmd_t c = {CP_CMD_REQ_INFO, 0, 0};
                    (void)cm_command(&M, node, &c);
                    last_req[j] = M.ms;
                }
                break;
            case 1:
                if (cm_param(&M, node, true, CP_PAR_STATUS_DIV, STATUS_DIV)) {
                    stage[j] = 2;
                }
                break;
            case 2:
                if (!cm_busy(&M, node)) {
                    stage[j] = (mj->last_result == CP_OK) ? 3 : 1;
                }
                break;
            case 3: {
                const cp_cmd_t c = {CP_CMD_ENABLE, CP_MODE_POSITION, 0};
                if (cm_command(&M, node, &c)) {
                    stage[j] = 4;
                }
                break;
            }
            case 4:
                if (!cm_busy(&M, node)) {
                    stage[j] = (mj->last_result == CP_OK) ? 5 : 3;
                }
                break;
            default:
                ready++;
                break;
            }
        }
        tick(&NEXT);
    }
    for (int j = 0; j < NJ; j++) {
        Q0[j] = M.j[j].pos / 100.0;
    }
    printf("master_demo: %d oynaq %u ms-də hazırdır (%s)\n", NJ, (unsigned)M.ms, canif_kind(CI));
    return 0;
}

/* Oynaq fəzasında demo (bus_sim.c-dəki hərəkətlər) */
static void run_joint_demo(void)
{
    /* stream: 500 Hz */
    const uint32_t t0 = M.ms;
    double         hold[2][NJ];
    memset(hold, 0, sizeof hold);
    static double ts_[NJ][6000], ps_[NJ][6000]; /* STATUS gələn anlar və mövqelər */
    int           ns_[NJ] = {0};
    uint32_t      last_ns[NJ];
    memset(last_ns, 0, sizeof last_ns);
    uint8_t states_or = 0;
    for (;;) {
        const double t = (double)(M.ms - t0) * 1e-3;
        if (t >= T_END) {
            break;
        }
        if ((M.ms - t0) % PERIOD_MS == 0u) {
            for (int j = 0; j < NJ; j++) {
                M.j[j].target = (int32_t)lround(traj(j, t - T_MOVE0) * 100.0);
            }
            cm_send_stream(&M);
        }
        for (int j = 0; j < NJ; j++) {
            const double a = M.j[j].pos / 100.0;
            states_or |= M.j[j].state;
            for (int h = 0; h < 2; h++) {
                if (t - T_MOVE0 >= HOLD[h][0] && t - T_MOVE0 < HOLD[h][1]) {
                    hold[h][j] = fmax(hold[h][j], fabs(a - W[j][h]));
                }
            }
            if (M.j[j].n_status != last_ns[j] && ns_[j] < 6000) {
                last_ns[j]      = M.j[j].n_status;
                ts_[j][ns_[j]]   = t - T_MOVE0;
                ps_[j][ns_[j]++] = a;
            }
        }
        tick(&NEXT);
    }

    printf("\n%-4s %11s %11s %9s %11s %11s %7s %7s\n", "", "dayanma 1", "dayanma 2", "gecikmə", "hərək. rms", "hərək. maks",
           "təkrar", "t/o");
    for (int j = 0; j < NJ; j++) {
        /* hərəkətdə xəta: sabit gecikməni (stream interpolyasiyası + STATUS yolu) ən yaxşı uyğunluqla çıxar */
        double best_rms = 1e9, best_d = 0.0, best_max = 0.0;
        for (double d = 0.0; d <= 0.010001; d += 0.0002) {
            double se = 0.0, mx = 0.0;
            int    n  = 0;
            for (int k = 0; k < ns_[j]; k++) {
                if (ts_[j][k] > 0.0 && ts_[j][k] < 4.0) {
                    const double e = ps_[j][k] - traj(j, ts_[j][k] - d);
                    se += e * e;
                    mx = fmax(mx, fabs(e));
                    n++;
                }
            }
            const double rms = n ? sqrt(se / n) : 0.0;
            if (rms < best_rms) {
                best_rms = rms;
                best_d   = d;
                best_max = mx;
            }
        }
        printf("J%-3d %10.3f° %10.3f° %6.1f ms %10.3f° %10.2f° %7u %7u\n", j + 1, hold[0][j], hold[1][j], best_d * 1e3,
               best_rms, best_max, (unsigned)M.j[j].n_retry, (unsigned)M.j[j].n_timeout);
    }
    printf("(Master-in gördüyü: node-ların STATUS-da bildirdiyi mövqe, 0.01° addım. J5 açıq döngüdür:\n"
           " o, valın yox, motorun mövqeyini bildirir, reduktor boşluğunu görmür.)\n");
    if (states_or & (CP_ST_FAULT | CP_ST_TIMEOUT | CP_ST_REJECTED)) {
        printf("DİQQƏT: stream zamanı FAULT/TIMEOUT/REJECTED biti görüldü (0x%02x)\n", states_or);
    }
}

/* ------------------------------------------------------------------------- */
/* Kartezian demo (-c)                                                        */
/* ------------------------------------------------------------------------- */
#define CART_HOLD_MS 400u   /* hər seqmentdən sonra dayanma                     */
#define CART_STAT_MS 200u   /* dayanma xətası bu son hissədə ölçülür            */
#define REC_MS       40000  /* qeyd buferi, ms                                   */
#define DELAY_MAX_MS 40

typedef struct {
    float q[NJ];
} qrec_t;

static qrec_t    CMD[REC_MS / PERIOD_MS]; /* komanda, hər stream periodunda      */
static float     REFP[REC_MS / PERIOD_MS][3]; /* istinad TCP (cart: T_d)          */
static int8_t    RSEG[REC_MS / PERIOD_MS];    /* istinadın seqmenti, −1 = dayanma  */
static float     EPATH[REC_MS];               /* ölçülən TCP-nin yoldan meyli, m   */
static qrec_t    MEAS[REC_MS];            /* ölçmə (son STATUS-lar), hər ms      */
static int8_t    SEG[REC_MS];             /* hərəkətdəki seqment, −1 = yox        */
static int8_t    HSEG[REC_MS];            /* dayanmanın son hissəsi: seqment      */
static lie_se3_t FK_CMD[REC_MS / PERIOD_MS], FK_MEAS[REC_MS];

static void meas_q(float *q)
{
    for (int j = 0; j < NJ; j++) {
        q[j] = (float)(M.j[j].pos / CDEG_RAD);
    }
}

static double p_dist(const float a[3], const float b[3])
{
    const double x = (double)a[0] - b[0], y = (double)a[1] - b[1], z = (double)a[2] - b[2];
    return sqrt(x * x + y * y + z * z);
}

static double r_dist(const lie_se3_t *A, const lie_se3_t *B)
{
    lie_se3_t D;
    float     xi[6];
    lie_se3_inv(A, &D);
    lie_se3_mul(&D, B, &D);
    lie_se3_log(&D, xi);
    return sqrt((double)(xi[0] * xi[0] + xi[1] * xi[1] + xi[2] * xi[2]));
}

/* p nöqtəsindən [a, b] parçasına məsafə */
static double seg_dist(const float p[3], const float a[3], const float b[3])
{
    double ab[3], ap[3], L2 = 0, t = 0, d2 = 0;
    for (int i = 0; i < 3; i++) {
        ab[i] = (double)b[i] - a[i];
        ap[i] = (double)p[i] - a[i];
        L2 += ab[i] * ab[i];
        t += ap[i] * ab[i];
    }
    t = (L2 > 0) ? fmin(1.0, fmax(0.0, t / L2)) : 0;
    for (int i = 0; i < 3; i++) {
        const double r = ap[i] - t * ab[i];
        d2 += r * r;
    }
    return sqrt(d2);
}

/* UTF-8 sətri ekranda `width` simvol enində çap et */
static void print_pad(const char *s, int width)
{
    int n = 0;
    for (const char *c = s; *c; c++) {
        n += ((*c & 0xC0) != 0x80);
    }
    printf("%s%*s", s, width > n ? width - n : 0, "");
}

static int run_cart_demo(const char *outdir)
{
    cart_cfg_t cfg;
    cart_default_config(&cfg);
    cfg.dt = (float)PERIOD_MS * 1e-3f;
    float q[NJ];
    meas_q(q);
    cart_t C;
    cart_init(&C, &kin_arm_model, &cfg, q);
    const lie_se3_t H = C.Td;
    cart_wp_t       wp[CART_PROG_N];
    cart_program(&H, wp);
    printf("\nKartezian proqram: TCP (%.3f, %.3f, %.3f) m-dən, %d seqment, alət ≤ %.2f m/s, ≤ %.1f rad/s\n",
           (double)H.p[0], (double)H.p[1], (double)H.p[2], CART_PROG_N, (double)cfg.v_max, (double)cfg.w_max);

    float    dur[CART_PROG_N], ep[CART_PROG_N];
    int      w = 0, rc = 0;
    bool     moving = false;
    uint32_t hold_from = 0;
    uint8_t  states_or = 0;
    int      n_ms = 0;
    const uint32_t t0 = M.ms;
    memset(SEG, -1, sizeof SEG);
    memset(HSEG, -1, sizeof HSEG);

    while (n_ms < REC_MS) {
        const uint32_t k = M.ms - t0;
        if (k >= (uint32_t)REC_MS) {
            break;
        }
        if (k % PERIOD_MS == 0u) {
            if (!moving && C.state == CART_IDLE && (w == 0 || k - hold_from >= CART_HOLD_MS)) {
                if (w == CART_PROG_N) {
                    break;
                }
                if (!cart_move_to(&C, &wp[w].T)) {
                    printf("cart_move_to rədd edildi (seqment %d, bayraqlar 0x%x)\n", w + 1, (unsigned)C.flags);
                    rc = 1;
                    break;
                }
                moving = true;
                dur[w] = C.dur;
            }
            const int rs = moving ? w : -1;
            cart_step(&C);
            memcpy(REFP[k / PERIOD_MS], C.Td.p, sizeof REFP[0]);
            RSEG[k / PERIOD_MS] = (int8_t)rs;
            if (C.state == CART_FAULT) {
                printf("CART_FAULT: seqment %d, bayraqlar 0x%x — hərəkət dayandırıldı\n", w + 1, (unsigned)C.flags);
                rc = 1;
                break;
            }
            if (moving && C.state == CART_IDLE) {
                ep[w]     = C.e_p_peak;
                moving    = false;
                hold_from = k + PERIOD_MS;
                w++;
            }
            for (int j = 0; j < NJ; j++) {
                M.j[j].target = (int32_t)lround((double)C.q[j] * CDEG_RAD);
            }
            cm_send_stream(&M);
            memcpy(CMD[k / PERIOD_MS].q, C.q, sizeof CMD[0].q);
        }
        meas_q(MEAS[k].q);
        SEG[k] = (int8_t)(moving ? w : -1);
        if (!moving && w > 0 && k >= hold_from + CART_HOLD_MS - CART_STAT_MS) {
            HSEG[k] = (int8_t)(w - 1);
        }
        for (int j = 0; j < NJ; j++) {
            states_or |= M.j[j].state;
        }
        n_ms = (int)k + 1;
        tick(&NEXT);
    }
    if (rc != 0 || w < CART_PROG_N) {
        printf("Kartezian proqram yarımçıq qaldı (%d/%d seqment)\n", w, CART_PROG_N);
        return 1;
    }

    /* --- təhlil: TCP pozası node-ların STATUS mövqelərindən FK ilə --- */
    for (int k = 0; k < n_ms; k++) {
        kin_fk(&kin_arm_model, MEAS[k].q, &FK_MEAS[k]);
    }
    for (int i = 0; i <= (n_ms - 1) / (int)PERIOD_MS; i++) {
        kin_fk(&kin_arm_model, CMD[i].q, &FK_CMD[i]);
    }
    /* sabit gecikmə (stream interpolyasiyası + STATUS yolu): ən yaxşı uyğunluq */
    int    best_d   = 0;
    double best_rms = 1e9;
    for (int d = 0; d <= DELAY_MAX_MS; d++) {
        double se = 0;
        int    n  = 0;
        for (int k = d; k < n_ms; k++) {
            if (SEG[k] >= 0) {
                const double e = p_dist(FK_MEAS[k].p, FK_CMD[(k - d) / (int)PERIOD_MS].p);
                se += e * e;
                n++;
            }
        }
        const double rms = n ? sqrt(se / n) : 0;
        if (rms < best_rms) {
            best_rms = rms;
            best_d   = d;
        }
    }

    /* yoldan meyl: ölçülən TCP-dən həmin seqmentin istinad yoluna (polilin) ən qısa məsafə */
    const int n_st = (n_ms - 1) / (int)PERIOD_MS + 1;
    for (int k = 0; k < n_ms; k++) {
        EPATH[k] = -1.0f;
        if (SEG[k] < 0) {
            continue;
        }
        double best = 1e9;
        for (int i = 0; i + 1 < n_st; i++) {
            if (RSEG[i] == SEG[k] && RSEG[i + 1] == SEG[k]) {
                best = fmin(best, seg_dist(FK_MEAS[k].p, REFP[i], REFP[i + 1]));
            }
        }
        EPATH[k] = (float)best;
    }

    printf("\nTCP: komanda (master hesablayır) və ölçülən (STATUS mövqelərindən FK), gecikmə %d ms çıxılıb\n", best_d);
    print_pad("seqment", 25);
    printf("%7s %10s │ %8s %8s %8s %9s │ %8s %7s\n", "müddət", "kom. xəta", "izl. rms", "izl.maks", "bucaq", "yoldan",
           "dayanma", "bucaq");
    print_pad("", 25);
    printf("%7s %10s │ %8s %8s %8s %9s │ %8s %7s\n", "s", "µm", "mm", "mm", "°", "mm", "mm", "°");
    double all_rms = 0, all_line = 0, all_hold = 0, all_hold_r = 0;
    int    all_n   = 0;
    double st_rms[CART_PROG_N], st_mx[CART_PROG_N], st_mr[CART_PROG_N], st_line[CART_PROG_N], st_hp[CART_PROG_N],
        st_hr[CART_PROG_N];
    int st_t0[CART_PROG_N], st_t1[CART_PROG_N];
    for (int s = 0; s < CART_PROG_N; s++) {
        const lie_se3_t *B  = &wp[s].T;
        double           se = 0, mx = 0, mr = 0, line = 0, hp = 0, hr = 0;
        int              n  = 0;
        st_t0[s] = -1;
        st_t1[s] = -1;
        for (int k = 0; k < n_ms; k++) {
            if (SEG[k] == s) {
                line     = fmax(line, (double)EPATH[k]);
                st_t0[s] = (st_t0[s] < 0) ? k : st_t0[s];
                st_t1[s] = k;
                if (k >= best_d) {
                    const lie_se3_t *Tc = &FK_CMD[(k - best_d) / (int)PERIOD_MS];
                    const double     e  = p_dist(FK_MEAS[k].p, Tc->p);
                    se += e * e;
                    mx = fmax(mx, e);
                    mr = fmax(mr, r_dist(&FK_MEAS[k], Tc));
                    n++;
                }
            }
            if (HSEG[k] == s) {
                hp = fmax(hp, p_dist(FK_MEAS[k].p, B->p));
                hr = fmax(hr, r_dist(&FK_MEAS[k], B));
            }
        }
        const double rms = n ? sqrt(se / n) : 0;
        all_rms += se;
        all_n += n;
        all_line   = fmax(all_line, line);
        all_hold   = fmax(all_hold, hp);
        all_hold_r = fmax(all_hold_r, hr);
        st_rms[s]  = rms;
        st_mx[s]   = mx;
        st_mr[s]   = mr;
        st_line[s] = line;
        st_hp[s]   = hp;
        st_hr[s]   = hr;
        print_pad(wp[s].name, 25);
        printf("%7.2f %10.1f │ %8.3f %8.3f %8.3f %9.3f │ %8.3f %7.3f\n", (double)dur[s], (double)ep[s] * 1e6,
               rms * 1e3, mx * 1e3, mr * 180.0 / PI_D, line * 1e3, hp * 1e3, hr * 180.0 / PI_D);
    }
    printf("Cəmi: izləmə rms %.3f mm, yoldan maks meyl %.3f mm, dayanmada maks %.3f mm / %.3f°\n",
           sqrt(all_rms / (all_n ? all_n : 1)) * 1e3, all_line * 1e3, all_hold * 1e3, all_hold_r * 180.0 / PI_D);
    printf("(kom. xəta: komanda edilən q-nun FK-sı ilə eyni andakı istinad poza arasındakı fərq — master-in payı.\n"
           " izl.: ölçülən TCP komandadan. yoldan: ölçülən TCP-dən ideal yola (düz xətt, nöqtə, vint) ən qısa məsafə.\n"
           " Ölçmə 0.01° addımlıdır: 0.5 m qolda ≈ 0.09 mm.\n"
           " J5 açıq döngüdür: motorun mövqeyini bildirir, reduktor boşluğunu master görmür.)\n");
    if (states_or & (CP_ST_FAULT | CP_ST_TIMEOUT | CP_ST_REJECTED)) {
        printf("DİQQƏT: stream zamanı FAULT/TIMEOUT/REJECTED biti görüldü (0x%02x)\n", states_or);
        rc = 1;
    }
    if (outdir == NULL) {
        return rc;
    }

    /* --- qeyd: hər stream periodunda bir sətir --- */
    char path[512];
    snprintf(path, sizeof path, "%s/cart_run.csv", outdir);
    FILE *f = fopen(path, "w");
    if (f == NULL) {
        perror(path);
        return 1;
    }
    fprintf(f, "t,seg,hseg");
    for (int j = 1; j <= NJ; j++) {
        fprintf(f, ",qc%d", j);
    }
    for (int j = 1; j <= NJ; j++) {
        fprintf(f, ",qm%d", j);
    }
    fprintf(f, ",pcx,pcy,pcz,pmx,pmy,pmz,prx,pry,prz,e_trk,e_path\n");
    for (int i = 0; i < n_st; i++) {
        const int k = i * (int)PERIOD_MS;
        fprintf(f, "%.3f,%d,%d", k * 1e-3, RSEG[i], HSEG[k]);
        for (int j = 0; j < NJ; j++) {
            fprintf(f, ",%.6f", (double)CMD[i].q[j]);
        }
        for (int j = 0; j < NJ; j++) {
            fprintf(f, ",%.6f", (double)MEAS[k].q[j]);
        }
        const float *pc = FK_CMD[i].p, *pm = FK_MEAS[k].p;
        fprintf(f, ",%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f", (double)pc[0], (double)pc[1], (double)pc[2],
                (double)pm[0], (double)pm[1], (double)pm[2], (double)REFP[i][0], (double)REFP[i][1],
                (double)REFP[i][2]);
        const double et = (k >= best_d) ? p_dist(pm, FK_CMD[(k - best_d) / (int)PERIOD_MS].p) : 0.0;
        fprintf(f, ",%.6f,%.6f\n", et, (double)EPATH[k]);
    }
    fclose(f);

    snprintf(path, sizeof path, "%s/cart_summary.json", outdir);
    f = fopen(path, "w");
    if (f == NULL) {
        perror(path);
        return 1;
    }
    fprintf(f, "{\n \"interface\": \"%s\",\n \"delay_ms\": %d,\n \"period_ms\": %u,\n \"hold_ms\": %u,\n",
            canif_kind(CI), best_d, PERIOD_MS, CART_HOLD_MS);
    fprintf(f, " \"cfg\": {\"v_max\": %g, \"w_max\": %g, \"a_max\": %g, \"alpha_max\": %g, \"k\": %g},\n",
            (double)cfg.v_max, (double)cfg.w_max, (double)cfg.a_max, (double)cfg.alpha_max, (double)cfg.servo.k_lin);
    fprintf(f, " \"home\": [%.6f, %.6f, %.6f],\n \"segments\": [\n", (double)H.p[0], (double)H.p[1], (double)H.p[2]);
    for (int s = 0; s < CART_PROG_N; s++) {
        fprintf(f,
                "  {\"name\": \"%s\", \"kind\": %d, \"goal\": [%.6f, %.6f, %.6f], \"dur\": %.3f, \"t0\": %.3f, "
                "\"t1\": %.3f, \"cmd_um\": %.2f, \"rms_mm\": %.4f, \"max_mm\": %.4f, \"ang_deg\": %.4f, "
                "\"path_mm\": %.4f, \"hold_mm\": %.4f, \"hold_deg\": %.4f}%s\n",
                wp[s].name, wp[s].kind, (double)wp[s].T.p[0], (double)wp[s].T.p[1], (double)wp[s].T.p[2],
                (double)dur[s], st_t0[s] * 1e-3, st_t1[s] * 1e-3, (double)ep[s] * 1e6, st_rms[s] * 1e3,
                st_mx[s] * 1e3, st_mr[s] * 180.0 / PI_D, st_line[s] * 1e3, st_hp[s] * 1e3, st_hr[s] * 180.0 / PI_D,
                s + 1 < CART_PROG_N ? "," : "");
    }
    fprintf(f, " ],\n \"totals\": {\"rms_mm\": %.4f, \"path_mm\": %.4f, \"hold_mm\": %.4f, \"hold_deg\": %.4f},\n",
            sqrt(all_rms / (all_n ? all_n : 1)) * 1e3, all_line * 1e3, all_hold * 1e3, all_hold_r * 180.0 / PI_D);
    fprintf(f, " \"ok\": %s\n}\n", rc == 0 ? "true" : "false");
    fclose(f);
    printf("Qeyd: %s/cart_run.csv, %s/cart_summary.json\n", outdir, outdir);
    return rc;
}

/* master "susur": node-lar watchdog ilə özləri dayanmalıdır; vəziyyəti INFO göstərəcək */
static void watchdog_check(void)
{
    const uint32_t ts = M.ms;
    while (M.ms - ts < 1200u) {
        tick(&NEXT);
    }
    int to = 0;
    for (int j = 0; j < NJ; j++) {
        to += (M.j[j].state & CP_ST_TIMEOUT) ? 1 : 0;
    }
    printf("Stream dayandırıldı: %d/%d node TIMEOUT bitini qoydu (watchdog işləyir)\n", to, NJ);
}

int main(int argc, char **argv)
{
    const char *ifname = "udp", *outdir = NULL;
    bool        cart   = false;
    int         opt;
    while ((opt = getopt(argc, argv, "i:co:h")) != -1) {
        switch (opt) {
        case 'i':
            ifname = optarg;
            break;
        case 'c':
            cart = true;
            break;
        case 'o':
            outdir = optarg;
            break;
        default:
            fprintf(stderr, "istifadə: %s [-i udp|vcan0|can0] [-c [-o DIR]]\n", argv[0]);
            return 2;
        }
    }
    char err[160];
    CI = canif_open(ifname, err, sizeof err);
    if (CI == NULL) {
        fprintf(stderr, "master_demo: %s\n", err);
        return 1;
    }
    cm_init(&M, NJ, (uint8_t)(PERIOD_MS * 10u), send_cb, NULL);
    clock_gettime(CLOCK_MONOTONIC, &NEXT);

    if (startup(ifname) != 0) {
        canif_close(CI);
        return 1;
    }
    int rc = 0;
    if (cart) {
        rc = run_cart_demo(outdir);
    } else {
        run_joint_demo();
    }
    watchdog_check();
    canif_close(CI);
    return rc;
}
