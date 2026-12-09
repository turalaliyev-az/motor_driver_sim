/*
 * node_emu — 6 virtual oynaq node-u, REAL VAXTDA, real CAN interfeysi üzərində.
 *
 * Hər node-un içində STM32-də işləyəcək eyni firmware kodu var (can_node + axis_* +
 * motor_ctrl / stepper_ctrl), motorun özü isə fizika modelidir (sim/plant.c,
 * sim/stepper_plant.c). Xaricdən baxanda bu proses CAN bus-a qoşulmuş 6 sürücü
 * lövhəsi kimi görünür: master (ROS 2 / ESP32) onu real robotdan ayırd etmir.
 *
 *   node_emu [-i udp|vcan0|can0] [-d DROP] [-g] [-q] [-B] [-s DIR]
 *     -i  CAN interfeysi (default: udp)
 *     -d  hər node-da qəbul edilən çərçivənin atılma ehtimalı (stress testi, default 0)
 *     -g  7-ci node: tutucu (step motor + T8 vint, açıq döngü)
 *     -q  hər saniyə vəziyyət sətrini çap etmə
 *     -B  reduktor boşluğunun kompensasiyasını söndür (firmware/backlash.c; müqayisə üçün)
 *     -s  hər node-un "flash"-ını DIR/nodeN.flash faylında saxla: SAVE edilmiş parametrlər (NODE_ID daxil)
 *         prosesin yenidən başlamasından sonra da qalır — real lövhə kimi (node_tool ilə quraşdırma testi)
 *
 * J1..J4: DC + ikili döngü, J5: step açıq döngü, J6: step + çıxış encoderi
 * (sim/bus_sim.c ilə eyni).  Hamısı 0°-dən başlayır. Qravitasiya burada yoxdur: qolun real dinamikası üçün
 * Gazebo (robot_arm_gazebo) eyni node kodunu (host/node_hw.c) işlədir.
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

#include "canif.h"
#include "canproto.h"
#include "node_hw.h"

#define PI_D     3.14159265358979323846
#define DEG      (PI_D / 180.0)
#define STEPS_MS 100 /* 1 ms = 100 fizika addımı (NHW_DT = 10 µs) */

static int      NJ = NHW_ARM_N - 1; /* -g ilə 7 */
static nhw_t    J[NHW_ARM_N];
static canif_t *CI;
static double   P_DROP;
static int      NO_BL; /* -B */
static const char *STORE_DIR; /* -s */
static unsigned long n_tx, n_tx_err, n_rx, n_drop;
static volatile sig_atomic_t g_stop;

/* çərçivə atma üçün (stress testi): node_hw-dan ayrı generator */
static uint64_t rng_state = 0xD1B54A32D192ED03ull;
static double   urand(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return ((double)(rng_state >> 11) + 0.5) * (1.0 / 9007199254740992.0);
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
        if (P_DROP > 0.0 && urand() < P_DROP) {
            n_drop++;
            continue;
        }
        (void)nhw_rx_push(&J[j], f);
    }
}

static void flash_path(int j, char *buf, size_t len)
{
    snprintf(buf, len, "%s/node%d.flash", STORE_DIR, j + 1);
}

/* fayl varsa flash-ı ondan yüklə və "lövhəni" yenidən aç */
static void flash_load(nhw_t *n, int j)
{
    char path[512];
    flash_path(j, path, sizeof path);
    FILE *fp = fopen(path, "rb");
    if (fp == NULL) {
        return;
    }
    const size_t got = fread(n->flash, 1, sizeof n->flash, fp);
    fclose(fp);
    if (got != sizeof n->flash) {
        fprintf(stderr, "node_emu: %s ölçüsü uyğun deyil, nəzərə alınmadı\n", path);
        memset(n->flash, 0xFF, sizeof n->flash);
        return;
    }
    nhw_reboot(n, CP_RST_POWER);
}

static void flash_store(nhw_t *n, int j)
{
    char path[512], tmp[520];
    flash_path(j, path, sizeof path);
    snprintf(tmp, sizeof tmp, "%s.tmp", path);
    FILE *fp = fopen(tmp, "wb");
    if (fp == NULL) {
        fprintf(stderr, "node_emu: %s: %s\n", tmp, strerror(errno));
        return;
    }
    const size_t put = fwrite(n->flash, 1, sizeof n->flash, fp);
    if (fclose(fp) != 0 || put != sizeof n->flash || rename(tmp, path) != 0) {
        fprintf(stderr, "node_emu: %s yazılmadı\n", path);
        return;
    }
    n->flash_dirty = false;
}

static void setup(void)
{
    for (int j = 0; j < NJ; j++) {
        nhw_init(&J[j], j, &NHW_ARM[j], !NO_BL, node_send, NULL);
        if (STORE_DIR != NULL) {
            flash_load(&J[j], j);
            if (nhw_node_id(&J[j]) != (uint8_t)(j + 1)) {
                printf("node_emu: J%d flash-dakı NODE_ID ilə: %u\n", j + 1, nhw_node_id(&J[j]));
            }
        }
    }
}

static double actual_deg(const nhw_t *n)
{
    return nhw_out_pos(n) / DEG;
}

static void print_status(double t, unsigned long overruns)
{
    unsigned long ovf = 0;
    printf("[node_emu %7.1f s]", t);
    for (int j = 0; j < NJ; j++) {
        const uint8_t s = nhw_state(&J[j]);
        const char   *st = (s & CP_ST_FAULT)       ? "FLT"
                           : (s & CP_ST_TIMEOUT)   ? "T/O"
                           : (s & CP_ST_REJECTED)  ? "REJ"
                           : (s & CP_ST_STREAMING) ? "STR"
                           : (s & CP_ST_ENABLED)   ? "EN "
                                                   : "off";
        if (J[j].kind == NHW_GRIP) {
            printf("  J%d %6.2f mm %s", j + 1, actual_deg(&J[j]) / 360.0 * 8.0, st);
        } else {
            printf("  J%d %8.2f° %s", j + 1, actual_deg(&J[j]), st);
        }
        ovf += J[j].n_rx_ovf;
    }
    printf("  | rx %lu tx %lu", n_rx, n_tx);
    if (n_drop || n_tx_err || ovf || overruns) {
        printf(" atıldı %lu tx_xəta %lu ovf %lu gecikmə %lu", n_drop, n_tx_err, ovf, overruns);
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
    while ((opt = getopt(argc, argv, "i:d:gqBs:h")) != -1) {
        switch (opt) {
        case 'i': ifname = optarg; break;
        case 'd': P_DROP = atof(optarg); break;
        case 'g': NJ = NHW_ARM_N; break;
        case 'q': quiet = 1; break;
        case 'B': NO_BL = 1; break;
        case 's': STORE_DIR = optarg; break;
        default:
            fprintf(stderr, "istifadə: %s [-i udp|vcan0|can0] [-d DROP] [-g] [-q] [-B] [-s DIR]\n", argv[0]);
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
           canif_kind(CI), 1e-3 / NHW_DT);
    if (P_DROP > 0.0) {
        printf("node_emu: stress testi: hər node qəbul etdiyi çərçivələrin %.1f%%-ni atır\n", P_DROP * 100.0);
    }
    fflush(stdout);

    struct timespec t0, next, now;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    next                    = t0;
    unsigned long overruns  = 0;
    unsigned long ms        = 0;

    while (!g_stop) {
        cp_frame_t f;
        while (canif_recv(CI, &f, 0) == 1) {
            dispatch(&f);
        }
        for (int s = 0; s < STEPS_MS; s++) {
            for (int j = 0; j < NJ; j++) {
                nhw_phys_step(&J[j]);
            }
        }
        ms++;
        if (STORE_DIR != NULL) {
            for (int j = 0; j < NJ; j++) {
                if (J[j].flash_dirty) {
                    flash_store(&J[j], j);
                }
            }
        }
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
