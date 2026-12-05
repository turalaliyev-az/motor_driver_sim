/*
 * master_demo — ROS-suz master: real CAN interfeysi üzərindən node-ları işə salır və
 * bus_sim.c-dəki hərəkətləri real vaxtda göndərir. ESP32 master proqramı üçün nümunədir
 * və node_emu (və ya real sürücülər) üçün sürətli yoxlamadır.
 *
 *   master_demo [-i udp|vcan0|can0]
 *
 * Xəta yalnız node-ların STATUS-da bildirdiyi mövqeyə görə ölçülür (0.01° addımla):
 * real robotda da master-in gördüyü budur.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "can_master.h"
#include "canif.h"

#define NJ         6
#define PERIOD_MS  2u
#define STATUS_DIV 2
#define SEG_LEN    1.0
#define T_MOVE0    0.3 /* hazır olandan sonra */
#define T_END      4.8

static const double W[NJ][3] = {
    {60.0, -30.0, 40.0}, {-45.0, 20.0, -60.0}, {90.0, 0.0, 80.0},
    {30.0, 29.5, 0.0},   {180.0, -90.0, 90.0}, {400.0, 250.0, 600.0},
};
static const double SEG_T0[3]  = {0.0, 1.5, 3.0}; /* T_MOVE0-dan sonra */
static const double HOLD[2][2] = {{1.2, 1.5}, {2.7, 3.0}};

static canif_t    *CI;
static cm_master_t M;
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

int main(int argc, char **argv)
{
    const char *ifname = "udp";
    if (argc == 3 && strcmp(argv[1], "-i") == 0) {
        ifname = argv[2];
    }
    char err[160];
    CI = canif_open(ifname, err, sizeof err);
    if (CI == NULL) {
        fprintf(stderr, "master_demo: %s\n", err);
        return 1;
    }
    cm_init(&M, NJ, (uint8_t)(PERIOD_MS * 10u), send_cb, NULL);
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);

    /* 1. işə salma: INFO -> STATUS_DIV -> ENABLE (bus_sim.c master_1ms ilə eyni) */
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
        tick(&next);
    }
    for (int j = 0; j < NJ; j++) {
        Q0[j] = M.j[j].pos / 100.0;
    }
    printf("master_demo: %d oynaq %u ms-də hazırdır (%s)\n", NJ, (unsigned)M.ms, canif_kind(CI));

    /* 2. stream: 500 Hz */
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
        tick(&next);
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

    /* 3. master "susur": node-lar watchdog ilə özləri dayanmalıdır; vəziyyəti INFO göstərəcək */
    const uint32_t ts = M.ms;
    while (M.ms - ts < 1200u) {
        tick(&next);
    }
    int to = 0;
    for (int j = 0; j < NJ; j++) {
        to += (M.j[j].state & CP_ST_TIMEOUT) ? 1 : 0;
    }
    printf("Stream dayandırıldı: %d/%d node TIMEOUT bitini qoydu (watchdog işləyir)\n", to, NJ);
    canif_close(CI);
    return 0;
}
