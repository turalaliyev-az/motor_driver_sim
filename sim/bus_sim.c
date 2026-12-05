/*
 * bus_sim — bütün motor sisteminin simulyasiyası (software-in-the-loop):
 *
 *   master (ESP32 rolunda: can_master.c)
 *     │  CAN 1 Mbit/s: ID prioriteti ilə arbitraj, bit-dəqiq çərçivə uzunluğu (CRC + stuffing)
 *     ├── J1..J4  DC motor : can_node + axis_dc      + motor_ctrl   <->  plant.c
 *     └── J5..J6  stepper  : can_node + axis_stepper + stepper_ctrl <->  stepper_plant.c
 *
 * firmware/ altındakı fayllar çipdəki kimi, dəyişmədən istifadə olunur.
 *
 * Stress testi: hər qəbuledicidə çərçivələrin P_DROP hissəsi atılır, P_DUP hissəsi
 * iki dəfə çatdırılır. Real CAN-da bu qədər itki olmur (hardware CRC + avtomatik
 * təkrar) — bu, protokolun dözümlülüyünü yoxlamaq üçündür.
 *
 * Ssenari:
 *   0 ms     node-lar açılır, INFO göndərir
 *   ...      master: STATUS_DIV=2 yazır, ENABLE edir (ACK ilə, lazım olsa təkrar)
 *   ...      master 500 Hz stream başlayır; 3 hərəkət (min-jerk, hər biri 1 s)
 *   3.6 s    master "donur" (stream kəsilir) -> node-lar özləri dayanmalıdır
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

#include "axis_dc.h"
#include "axis_stepper.h"
#include "can_master.h"
#include "can_node.h"
#include "canproto.h"
#include "motor_ctrl.h"
#include "plant.h"
#include "stepper_ctrl.h"
#include "stepper_plant.h"

#define PI_D  3.14159265358979323846
#define DEG   (PI_D / 180.0)
#define DT    1e-5 /* fizika addımı */
#define T_END 4.2

#define STREAM_PERIOD_MS 2u
#define STREAM_STOP_T    3.6
#define P_DROP           0.01
#define P_DUP            0.005
#define OUT_NOISE        (0.01 * DEG)
#define I_NOISE          0.01
#define STATUS_DIV       2

#define WIN_A 0.4 /* bus statistikası pəncərəsi */
#define WIN_B 3.5

/* ------------------------------------------------------------------------- */
/* Oynaqlar və trayektoriya                                                   */
/* ------------------------------------------------------------------------- */
enum { K_DC, K_ST };

typedef struct {
    int         kind;
    int         fb;
    double      q0;
    double      w[3];
    const char *name;
} jdef_t;

static const jdef_t JD[] = {
    {K_DC, MC_FB_DUAL, 0.0, {60.0, -30.0, 40.0}, "J1 DC"},
    {K_DC, MC_FB_DUAL, 0.0, {-45.0, 20.0, -60.0}, "J2 DC"},
    {K_DC, MC_FB_DUAL, 10.0, {90.0, 0.0, 80.0}, "J3 DC"},
    {K_DC, MC_FB_DUAL, 0.0, {30.0, 29.5, 0.0}, "J4 DC (0.5° geri)"},
    {K_ST, SC_FB_OPEN, 0.0, {180.0, -90.0, 90.0}, "J5 step, açıq döngü"},
    {K_ST, SC_FB_DUAL, 0.0, {400.0, 250.0, 600.0}, "J6 step + çıxış enc."},
};
#define NJ ((int)(sizeof JD / sizeof JD[0]))

static const double SEG_T0[3] = {0.3, 1.8, 3.3};
#define SEG_LEN 1.0
static const double HOLD[2][2] = {{1.5, 1.8}, {3.0, 3.3}};

static double min_jerk(double s)
{
    return s * s * s * (10.0 - 15.0 * s + 6.0 * s * s);
}

static double traj_deg(int j, double t)
{
    double q = JD[j].q0;
    for (int s = 0; s < 3; s++) {
        const double from = (s == 0) ? JD[j].q0 : JD[j].w[s - 1];
        if (t >= SEG_T0[s]) {
            double tau = (t - SEG_T0[s]) / SEG_LEN;
            if (tau > 1.0) {
                tau = 1.0;
            }
            q = from + (JD[j].w[s] - from) * min_jerk(tau);
        }
    }
    return q;
}

/* ------------------------------------------------------------------------- */
/* Səs-küy                                                                    */
/* ------------------------------------------------------------------------- */
static uint64_t rng_state = 0x9E3779B97F4A7C15ull;

static double urand(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return ((double)(rng_state >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}

static double gauss(double sigma)
{
    return sigma * sqrt(-2.0 * log(urand())) * cos(2.0 * PI_D * urand());
}

static uint16_t out_encoder_raw(double th, int32_t cpr)
{
    const double lsb = 2.0 * PI_D / (double)cpr;
    const long   q   = (long)floor((th + gauss(OUT_NOISE)) / lsb + 0.5);
    long         r   = q % cpr;
    if (r < 0) {
        r += cpr;
    }
    return (uint16_t)r;
}

/* ------------------------------------------------------------------------- */
/* Node-lar                                                                   */
/* ------------------------------------------------------------------------- */
#define RXQ 64

typedef struct {
    int      kind;
    unsigned off; /* ISR fazasının sürüşməsi, fizika addımı ilə */

    plant_t pl;
    mc_t    mc;
    double  V;

    stepper_plant_t sp;
    sc_t            sc;

    cn_axis_t  axis;
    cn_node_t  node;
    cp_frame_t rx[RXQ];
    unsigned   rx_h, rx_t;

    double t_timeout;
    double hold_err[2];
    double pos_at_stop_end; /* son 0.2 s-də sürüşmə yoxlaması */
} jnode_t;

static jnode_t     J[NJ];
static cm_master_t M;
static uint64_t    g_now_us;

/* ------------------------------------------------------------------------- */
/* CAN bus modeli                                                             */
/* ------------------------------------------------------------------------- */
#define BUSQ 256

typedef struct {
    cp_frame_t f;
    int        src; /* -1 = master */
    uint64_t   t_q;
    uint64_t   t_start;
    unsigned   bits;
} bpend_t;

static FILE *flog; /* out/bus_frames.csv: hər çərçivə (vizualizasiya üçün) */

static bpend_t  bq[BUSQ];
static unsigned bq_n;
static int      bus_busy;
static bpend_t  bcur;
static uint64_t bus_free_at;

static struct {
    uint64_t bits_win, frames_win;
    uint64_t bits_stream, n_stream, bits_status, n_status;
    uint64_t lat_sum, lat_n, lat_max;
    uint64_t naive_bits_win;
    unsigned drops, dups, tx_overflow, rx_overflow;
} BS;

/* Klassik CAN 2.0A çərçivəsinin bit sayı: CRC-15 hesablanır, bit stuffing sayılır. */
static unsigned frame_bits(const cp_frame_t *f)
{
    uint8_t  b[128];
    unsigned n = 0;
    b[n++]     = 0; /* SOF */
    for (int i = 10; i >= 0; i--) {
        b[n++] = (uint8_t)((f->id >> i) & 1u);
    }
    b[n++] = 0; /* RTR */
    b[n++] = 0; /* IDE */
    b[n++] = 0; /* r0  */
    for (int i = 3; i >= 0; i--) {
        b[n++] = (uint8_t)((f->len >> i) & 1u);
    }
    for (unsigned k = 0; k < f->len; k++) {
        for (int i = 7; i >= 0; i--) {
            b[n++] = (uint8_t)((f->data[k] >> i) & 1u);
        }
    }
    uint16_t crc = 0;
    for (unsigned i = 0; i < n; i++) {
        const unsigned nxt = b[i] ^ ((crc >> 14) & 1u);
        crc                = (uint16_t)((crc << 1) & 0x7FFFu);
        if (nxt) {
            crc ^= 0x4599u;
        }
    }
    for (int i = 14; i >= 0; i--) {
        b[n++] = (uint8_t)((crc >> i) & 1u);
    }
    unsigned stuff = 0, run = 1;
    uint8_t  prev  = b[0];
    for (unsigned i = 1; i < n; i++) {
        if (b[i] == prev) {
            if (++run == 5) {
                stuff++;
                prev = (uint8_t)!prev; /* doldurma biti yeni ardıcıllığı başlayır */
                run  = 1;
            }
        } else {
            prev = b[i];
            run  = 1;
        }
    }
    return n + stuff + 13u; /* + CRC delim, ACK, ACK delim, EOF(7), IFS(3) */
}

static void bus_send(int src, const cp_frame_t *f)
{
    if (bq_n >= BUSQ) {
        BS.tx_overflow++;
        return;
    }
    bq[bq_n].f   = *f;
    bq[bq_n].src = src;
    bq[bq_n].t_q = g_now_us;
    bq_n++;
}

static void master_send(void *u, const cp_frame_t *f)
{
    (void)u;
    bus_send(-1, f);
}

static void node_send(void *u, const cp_frame_t *f)
{
    bus_send((int)(intptr_t)u, f);
}

static void rx_push(jnode_t *n, const cp_frame_t *f)
{
    const unsigned nx = (n->rx_h + 1u) % RXQ;
    if (nx == n->rx_t) {
        BS.rx_overflow++;
        return;
    }
    n->rx[n->rx_h] = *f;
    n->rx_h        = nx;
}

static void rx_drain(jnode_t *n)
{
    while (n->rx_t != n->rx_h) {
        cn_rx(&n->node, &n->rx[n->rx_t]);
        n->rx_t = (n->rx_t + 1u) % RXQ;
    }
}

/* 0 = atıldı, 1 = çatdı, 2 = iki dəfə çatdı */
static int receive(int dst, const cp_frame_t *f)
{
    if (urand() < P_DROP) {
        BS.drops++;
        return 0;
    }
    const int copies = (urand() < P_DUP) ? 2 : 1;
    if (copies == 2) {
        BS.dups++;
    }
    for (int c = 0; c < copies; c++) {
        if (dst < 0) {
            cm_rx(&M, f);
        } else {
            rx_push(&J[dst], f);
        }
    }
    return copies;
}

static void deliver(const bpend_t *p)
{
    if (CP_ID_FUNC(p->f.id) == CP_FUNC_STREAM) {
        const uint64_t lat = g_now_us - p->t_q;
        BS.lat_sum += lat;
        BS.lat_n++;
        if (lat > BS.lat_max) {
            BS.lat_max = lat;
        }
    }
    unsigned drop_mask = 0, dup_mask = 0; /* bit 0 = master, bit j+1 = Jj */
    for (int dst = -1; dst < NJ; dst++) {
        if (dst == p->src) {
            continue;
        }
        const int r = receive(dst, &p->f);
        if (r == 0) {
            drop_mask |= 1u << (dst + 1);
        } else if (r == 2) {
            dup_mask |= 1u << (dst + 1);
        }
    }
    if (flog != NULL) {
        fprintf(flog, "%llu,%u,%u,%d,%u,%u,%u\n", (unsigned long long)p->t_start, p->bits,
                (unsigned)p->f.id, p->src, (unsigned)p->f.len, drop_mask, dup_mask);
    }
}

static void bus_step(double t)
{
    if (bus_busy && g_now_us >= bus_free_at) {
        bus_busy = 0;
        deliver(&bcur);
    }
    if (!bus_busy && bq_n > 0) {
        unsigned best = 0;
        for (unsigned i = 1; i < bq_n; i++) {
            if (bq[i].f.id < bq[best].f.id) { /* arbitraj: kiçik ID qalib gəlir */
                best = i;
            }
        }
        bcur = bq[best];
        memmove(&bq[best], &bq[best + 1], (bq_n - best - 1u) * sizeof bq[0]);
        bq_n--;
        const unsigned bits = frame_bits(&bcur.f);
        bcur.t_start        = g_now_us;
        bcur.bits           = bits;
        bus_free_at         = g_now_us + bits; /* 1 Mbit/s: 1 bit = 1 µs */
        bus_busy            = 1;
        if (t >= WIN_A && t < WIN_B) {
            BS.bits_win += bits;
            BS.frames_win++;
            if (CP_ID_FUNC(bcur.f.id) == CP_FUNC_STREAM) {
                BS.bits_stream += bits;
                BS.n_stream++;
            } else if (CP_ID_FUNC(bcur.f.id) == CP_FUNC_STATUS) {
                BS.bits_status += bits;
                BS.n_status++;
            }
        }
    }
}

/* Müqayisə üçün: "sadə" protokol — hər oynağa hər periodda 8 baytlıq komanda
 * (int32 mövqe 0.001°, int16 sürət, int16 cərəyan limiti) və 8 baytlıq status. */
static void count_naive(void)
{
    for (int j = 0; j < NJ; j++) {
        cp_frame_t   f;
        const int32_t p = M.j[j].target * 10;
        f.id            = (uint16_t)(0x200u + (unsigned)j + 1u);
        f.len           = 8;
        memset(f.data, 0, 8);
        memcpy(f.data, &p, 4);
        const int16_t v = (int16_t)(j * 37), il = 3000;
        memcpy(&f.data[4], &v, 2);
        memcpy(&f.data[6], &il, 2);
        BS.naive_bits_win += frame_bits(&f);
        f.id = (uint16_t)(0x180u + (unsigned)j + 1u);
        const int32_t pm = M.j[j].pos * 10;
        const int16_t cm = M.j[j].current_ma;
        memcpy(f.data, &pm, 4);
        memcpy(&f.data[6], &cm, 2);
        BS.naive_bits_win += frame_bits(&f);
    }
}

/* ------------------------------------------------------------------------- */
/* Master məntiqi (ESP32-də işləyəcək koda bənzər)                            */
/* ------------------------------------------------------------------------- */
static int    stage[NJ];
static int    streaming   = 0;
static double t_all_ready = -1.0;
static uint32_t last_req_ms[NJ];

static void master_1ms(double t)
{
    cm_tick_1ms(&M);

    if (!streaming) {
        int ready = 0;
        for (int j = 0; j < NJ; j++) {
            const uint8_t node = (uint8_t)(j + 1);
            cm_joint_t   *mj   = cm_joint(&M, node);
            switch (stage[j]) {
            case 0: /* INFO gözlə; 20 ms-dən sonra hələ yoxdursa, istə */
                if (mj->present) {
                    stage[j] = 1;
                } else if (M.ms >= 20u && !cm_busy(&M, node) && M.ms - last_req_ms[j] >= 20u) {
                    const cp_cmd_t c = {CP_CMD_REQ_INFO, 0, 0};
                    (void)cm_command(&M, node, &c);
                    last_req_ms[j] = M.ms;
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
        if (ready == NJ) {
            streaming   = 1;
            t_all_ready = t;
        }
        return;
    }

    if (t >= STREAM_STOP_T) {
        return; /* master "dondu" */
    }
    if (M.ms % STREAM_PERIOD_MS == 0u) {
        for (int j = 0; j < NJ; j++) {
            M.j[j].target = (int32_t)lround(traj_deg(j, t) * 100.0);
        }
        cm_send_stream(&M);
        if (t >= WIN_A && t < WIN_B) {
            count_naive();
        }
    }
}

/* ------------------------------------------------------------------------- */

static void setup(void)
{
    for (int j = 0; j < NJ; j++) {
        jnode_t *n = &J[j];
        n->kind    = JD[j].kind;
        n->off     = (unsigned)(7 * j + 3);
        n->t_timeout = -1.0;

        if (n->kind == K_DC) {
            plant_default(&n->pl);
            n->pl.th_L = JD[j].q0 * DEG;
            n->pl.th_m = n->pl.th_L * n->pl.N;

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
            sc_config_t cfg;
            sc_default_config(&cfg);
            cfg.steps_per_rev = 200;
            cfg.microsteps    = (int32_t)n->sp.microsteps;
            cfg.gear_ratio    = (float)n->sp.N;
            cfg.i_run         = (float)n->sp.I;
            cfg.vel_max       = (float)(720.0 * DEG);
            cfg.feedback      = (sc_feedback_t)JD[j].fb;
            sc_init(&n->sc, &cfg);
            axis_stepper_bind(&n->axis, &n->sc);
        }
        cn_init(&n->node, (uint8_t)(j + 1), &n->axis, node_send, (void *)(intptr_t)j);
    }
    cm_init(&M, (uint8_t)NJ, (uint8_t)(STREAM_PERIOD_MS * 10u), master_send, NULL);
}

/* printf("%-Ns") baytları sayır; ə, ı, ° kimi simvollar üçün sütunu düzəlt. */
static void print_name(const char *s, int width)
{
    int chars = 0;
    for (const char *p = s; *p != '\0'; p++) {
        if (((unsigned char)*p & 0xC0u) != 0x80u) {
            chars++;
        }
    }
    printf("%s%*s", s, width > chars ? width - chars : 0, "");
}

static double actual_deg(const jnode_t *n)
{
    return (n->kind == K_DC ? n->pl.th_L : n->sp.th_L) / DEG;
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

int main(void)
{
    mkdir("out", 0755);
    setup();
    flog = fopen("out/bus_frames.csv", "w");
    if (flog != NULL) {
        fprintf(flog, "t_us,bits,id,src,len,drop_mask,dup_mask\n");
    }

    FILE *log[NJ];
    for (int j = 0; j < NJ; j++) {
        char path[64];
        snprintf(path, sizeof path, "out/bus_J%d.csv", j + 1);
        log[j] = fopen(path, "w");
        if (log[j] == NULL) {
            perror(path);
            return 1;
        }
        fprintf(log[j], "# %s\n", JD[j].name);
        fprintf(log[j], "t,target_deg,setpoint_deg,actual_deg,state\n");
    }

    int32_t  ref_at_check[NJ], tgt_at_check[NJ];
    uint32_t timeouts_before_stop = 0, rejects_before_stop = 0;
    double   pos_end_check[NJ];

    const long n_steps = (long)(T_END / DT + 0.5);
    for (long k = 0; k < n_steps; k++) {
        const double t = (double)k * DT;
        g_now_us       = (uint64_t)k * 10u;

        for (int j = 0; j < NJ; j++) {
            jnode_t *n = &J[j];
            if ((unsigned long)k >= n->off && ((unsigned long)k - n->off) % 5u == 0u) {
                node_isr(n);
            }
            if (n->kind == K_DC) {
                plant_step(&n->pl, n->V, DT);
            } else {
                stepper_plant_step(&n->sp, DT);
            }
        }

        if (k % 100 == 50) {
            master_1ms(t);
        }
        bus_step(t);

        if (k % 20 == 0) { /* log: 5 kHz */
            for (int j = 0; j < NJ; j++) {
                jnode_t     *n  = &J[j];
                const double sp = (n->kind == K_DC ? (double)n->mc.sp_pos : (double)n->sc.sp_pos) / DEG;
                const double a  = actual_deg(n);
                /* master-in nəzərdə tutduğu yol; stream kəsiləndən sonra son göndərilən hədəf */
                const double path = (streaming && t < STREAM_STOP_T) ? traj_deg(j, t)
                                                                      : (double)M.j[j].target / 100.0;
                fprintf(log[j], "%.4f,%.4f,%.4f,%.4f,%u\n", t, path, sp, a, (unsigned)cn_state(&n->node));
            }
        }
        if (k % 100 == 0) {
            for (int j = 0; j < NJ; j++) {
                jnode_t     *n = &J[j];
                const double a = actual_deg(n);
                for (int h = 0; h < 2; h++) {
                    if (t >= HOLD[h][0] && t < HOLD[h][1]) {
                        const double e = fabs(a - JD[j].w[h]);
                        if (e > n->hold_err[h]) {
                            n->hold_err[h] = e;
                        }
                    }
                }
                if (n->t_timeout < 0.0 && (n->node.flags & CP_ST_TIMEOUT) != 0u) {
                    n->t_timeout = t;
                }
            }
        }

        if (k == (long)(3.25 / DT)) {
            for (int j = 0; j < NJ; j++) {
                ref_at_check[j] = J[j].node.ref;
                tgt_at_check[j] = M.j[j].target;
            }
        }
        if (k == (long)(STREAM_STOP_T / DT) - 1) {
            for (int j = 0; j < NJ; j++) {
                timeouts_before_stop += J[j].node.n_timeout;
                rejects_before_stop += J[j].node.n_rejected;
            }
        }
        if (k == (long)((T_END - 0.2) / DT)) {
            for (int j = 0; j < NJ; j++) {
                pos_end_check[j] = actual_deg(&J[j]);
            }
        }
    }
    for (int j = 0; j < NJ; j++) {
        fclose(log[j]);
    }

    /* ---------------- Hesabat ---------------- */
    printf("=== Sistem simulyasiyası: master + %d oynaq, CAN 1 Mbit/s, stream %u Hz ===\n", NJ,
           1000u / STREAM_PERIOD_MS);
    printf("Stress testi: hər qəbuledicidə çərçivələrin %.1f%%-i atılır, %.1f%%-i təkrarlanır\n\n",
           P_DROP * 100.0, P_DUP * 100.0);
    printf("Başlanğıc (INFO -> STATUS_DIV -> ENABLE, ACK ilə): bütün oynaqlar %.1f ms-də hazır\n\n",
           t_all_ready * 1000.0);

    printf("Dayanma zamanı çıxış valının xətası (real mövqe, hədəfə görə):\n");
    printf("  ");
    print_name("Oynaq", 24);
    printf("   1-ci dayanma     2-ci dayanma   stream hədəfi node-da\n");
    for (int j = 0; j < NJ; j++) {
        printf("  ");
        print_name(JD[j].name, 24);
        for (int h = 0; h < 2; h++) {
            printf("       %s %6.3f°", J[j].hold_err[h] <= 0.1 ? "OK" : "XX", J[j].hold_err[h]);
        }
        printf("   %s (%.2f°)\n", ref_at_check[j] == tgt_at_check[j] ? "bit-dəqiq" : "FƏRQLİ",
               (double)ref_at_check[j] / 100.0);
    }

    const double win_us     = (WIN_B - WIN_A) * 1e6;
    const double load       = (double)BS.bits_win / win_us * 100.0;
    const double load_naive = (double)BS.naive_bits_win / win_us * 100.0;
    const double avg_stream = (double)BS.bits_stream / (double)BS.n_stream;
    const double avg_status = (double)BS.bits_status / (double)BS.n_status;
    const double groups     = (double)((NJ + 2) / 3);
    printf("\nCAN bus (stream zamanı, %.1f–%.1f s):\n", WIN_A, WIN_B);
    printf("  Bu protokol (STATUS_DIV=%d): yük %.1f%%  (%.0f çərçivə/s)\n", STATUS_DIV, load,
           (double)BS.frames_win / (WIN_B - WIN_A));
    printf("  Sadə protokol (hər oynağa 8+8 bayt, hər period): yük %.1f%%\n", load_naive);
    printf("  Nisbət: %.2f   |   STREAM çərçivəsi orta %.0f bit, STATUS orta %.0f bit\n",
           load / load_naive, avg_stream, avg_status);
    printf("  STATUS tezliyinə görə hesablanmış yük:");
    for (int d = 1; d <= 3; d++) {
        const double bits = groups * avg_stream + (double)NJ * avg_status / (double)d;
        printf("  div=%d: %.1f%%", d, bits / (STREAM_PERIOD_MS * 1000.0) * 100.0);
    }
    printf("\n  STREAM gecikməsi (növbə + ötürmə): orta %.0f µs, maks %llu µs\n",
           (double)BS.lat_sum / (double)BS.lat_n, (unsigned long long)BS.lat_max);

    uint32_t dup = 0, lost = 0, bad = 0;
    for (int j = 0; j < NJ; j++) {
        dup += J[j].node.n_dup;
        lost += J[j].node.n_lost;
        bad += J[j].node.n_bad;
    }
    uint32_t retry = 0, ctimeout = 0;
    for (int j = 0; j < NJ; j++) {
        retry += M.j[j].n_retry;
        ctimeout += M.j[j].n_timeout;
    }
    printf("\nDözümlülük:\n");
    printf("  Bus: %u çərçivə atıldı, %u təkrarlandı; növbə daşması: tx %u, rx %u\n", BS.drops,
           BS.dups, BS.tx_overflow, BS.rx_overflow);
    printf("  Node-lar: %u təkrar STREAM aşkarlanıb atıldı, %u itən STREAM ekstrapolyasiya ilə keçildi, "
           "%u xətalı çərçivə\n",
           dup, lost, bad);
    printf("  Master: %u komanda təkrar göndərildi, %u cavabsız qaldı\n", retry, ctimeout);
    printf("  Stream dayanmazdan əvvəl: %u saxta timeout, %u rədd edilmiş stream\n",
           timeouts_before_stop, rejects_before_stop);

    printf("\nWatchdog (master t = %.3f s-də dondu):\n", STREAM_STOP_T);
    for (int j = 0; j < NJ; j++) {
        const double drift = fabs(actual_deg(&J[j]) - pos_end_check[j]);
        if (J[j].t_timeout >= 0.0) {
            printf("  ");
            print_name(JD[j].name, 24);
            printf(" TIMEOUT %.0f ms sonra; son 0.2 s-də dəyişmə %.4f°\n",
                   (J[j].t_timeout - STREAM_STOP_T) * 1000.0, drift);
        } else {
            printf("  ");
            print_name(JD[j].name, 24);
            printf(" TIMEOUT görünmədi!\n");
        }
    }
    uint32_t faults = 0;
    for (int j = 0; j < NJ; j++) {
        faults |= (uint32_t)J[j].axis.fault(J[j].axis.ctx);
    }
    printf("\nMotor xətaları (fault): %s\n", faults ? "VAR" : "yoxdur");

    if (flog != NULL) {
        fclose(flog);
    }
    FILE *js = fopen("out/bus_summary.json", "w");
    if (js != NULL) {
        fprintf(js, "{\n \"stream_hz\": %u, \"stream_stop_s\": %.3f, \"p_drop\": %.3f, \"p_dup\": %.3f,\n",
                1000u / STREAM_PERIOD_MS, STREAM_STOP_T, P_DROP, P_DUP);
        fprintf(js, " \"all_ready_ms\": %.2f, \"status_div\": %d,\n", t_all_ready * 1000.0, STATUS_DIV);
        fprintf(js, " \"load\": %.2f, \"load_naive\": %.2f, \"load_div\": [", load, load_naive);
        for (int d = 1; d <= 3; d++) {
            const double bits = groups * avg_stream + (double)NJ * avg_status / (double)d;
            fprintf(js, "%s%.2f", d > 1 ? ", " : "", bits / (STREAM_PERIOD_MS * 1000.0) * 100.0);
        }
        fprintf(js, "],\n \"lat_avg_us\": %.0f, \"lat_max_us\": %llu, \"frames_per_s\": %.0f,\n",
                (double)BS.lat_sum / (double)BS.lat_n, (unsigned long long)BS.lat_max,
                (double)BS.frames_win / (WIN_B - WIN_A));
        fprintf(js, " \"drops\": %u, \"dups\": %u, \"node_dup\": %u, \"node_lost\": %u, \"retries\": %u, "
                    "\"unanswered\": %u, \"false_timeouts\": %u, \"rejects\": %u, \"faults\": %u,\n",
                BS.drops, BS.dups, dup, lost, retry, ctimeout, timeouts_before_stop, rejects_before_stop, faults);
        fprintf(js, " \"joints\": [\n");
        for (int j = 0; j < NJ; j++) {
            fprintf(js, "  {\"name\": \"%s\", \"kind\": \"%s\", \"hold\": [%.4f, %.4f], \"waypoints\": [%.2f, %.2f, %.2f, %.2f], "
                        "\"exact\": %s, \"timeout_ms\": %.1f}%s\n",
                    JD[j].name, JD[j].kind == K_DC ? "dc" : "stepper", J[j].hold_err[0], J[j].hold_err[1],
                    JD[j].q0, JD[j].w[0], JD[j].w[1], JD[j].w[2],
                    ref_at_check[j] == tgt_at_check[j] ? "true" : "false",
                    J[j].t_timeout >= 0.0 ? (J[j].t_timeout - STREAM_STOP_T) * 1000.0 : -1.0,
                    j + 1 < NJ ? "," : "");
        }
        fprintf(js, " ]\n}\n");
        fclose(js);
    }
    printf("CSV: out/bus_J*.csv   Qrafik: python3 sim/plot_bus.py\n");
    return 0;
}
