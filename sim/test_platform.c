/*
 * test_platform — node platformasının portativ hissələrinin testləri (PC-də):
 *
 *   [1] CRC-32, bxCAN bit taymingi və filtrlər, USART BRR, ADC JSQR (F4 xüsusiyyəti)
 *   [2] AS5047P çərçivələri və oxuma ardıcıllığı (sensor modeli: boru kəməri, paritet, EF, maqnit)
 *   [3] STEP paket planlayıcısı (TIM8 RCR), port məntiqi ilə hədəfin izlənməsi
 *   [4] NTC, TMC2209 çərçivələri / CRC8 / cərəyan / MRES
 *   [5] param_store: çox yazı, sektor dəyişməsi, yazının HƏR sözündə və silmənin ortasında qida kəsilməsi
 *   [6] node_sys + can_node + motor_ctrl: tormoz ardıcıllığı, gecikən ENABLE ACK, qorumalar, parametrlər,
 *       SAVE / RESET_PARAMS / REBOOT, "yenidən açılış"da bərpa
 *   [7] node_sys + stepper_ctrl: Vbus debounce, reconfigure
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "as5047.h"
#include "axis_dc.h"
#include "axis_stepper.h"
#include "can_node.h"
#include "node_sys.h"
#include "ntc.h"
#include "param_store.h"
#include "periph_calc.h"
#include "step_plan.h"
#include "tmc2209.h"

static int n_ok, n_fail;
#define CHECK(c)                                                       \
    do {                                                               \
        if (c) {                                                       \
            n_ok++;                                                    \
        } else {                                                       \
            n_fail++;                                                  \
            printf("  UĞURSUZ %s:%d: %s\n", __FILE__, __LINE__, #c);   \
        }                                                              \
    } while (0)

static uint64_t rs = 0x243F6A8885A308D3ull;
static uint32_t rnd(void)
{
    rs ^= rs << 13;
    rs ^= rs >> 7;
    rs ^= rs << 17;
    return (uint32_t)(rs >> 16);
}

/* ========================================================================= */

static void test_calc(void)
{
    printf("[1] CRC-32, bxCAN, USART, ADC\n");
    CHECK(ps_crc32(0u, "123456789", 9u) == 0xCBF43926u); /* standart test vektoru */
    CHECK(ps_crc32(ps_crc32(0u, "1234", 4u), "56789", 5u) == 0xCBF43926u);

    bxcan_timing_t t;
    CHECK(bxcan_timing(42000000u, 1000000u, 875u, &t));
    CHECK(t.brp == 3u && t.bs1 == 11u && t.bs2 == 2u && t.sjw == 2u && t.sp_permille == 857u);
    CHECK(bxcan_btr(&t) == 0x011A0002u);
    /* bitrate tam alınır: f / (brp · ntq) */
    const uint32_t rates[] = {1000000u, 500000u, 250000u, 125000u};
    for (unsigned k = 0u; k < 4u; k++) {
        CHECK(bxcan_timing(42000000u, rates[k], 875u, &t) &&
              42000000u == (uint32_t)t.brp * t.ntq * rates[k] && t.sp_permille >= 800u && t.sp_permille <= 900u);
    }
    CHECK(!bxcan_timing(42000000u, 1100000u, 875u, &t)); /* dəqiq alınmır -> rədd */
    CHECK(bxcan_filter16(0x181u) == 0x3020u && bxcan_tir(0x281u) == (0x281u << 21));

    CHECK(usart_brr(42000000u, 115200u) == 365u); /* 0x16D: 42e6/115200 = 364.58 */

    /* HAL-ın düsturu: rank r (1-dən) JSQ-də 5·(r + 3 − n) sürüşmədədir */
    const uint8_t ch[4] = {0u, 1u, 3u, 7u};
    for (unsigned n = 1u; n <= 4u; n++) {
        uint32_t ref = (uint32_t)(n - 1u) << 20;
        for (unsigned r = 1u; r <= n; r++) {
            ref |= (uint32_t)ch[r - 1u] << (5u * (r + 3u - n));
        }
        CHECK(adc_jsqr(ch, n) == ref);
    }
    CHECK(adc_jsqr(ch, 3u) == 0x218400u);
}

/* ---- AS5047P modeli: hər cavab bir əvvəlki komandanın nəticəsidir ---- */
typedef struct {
    uint16_t prev;  /* əvvəlki komanda */
    uint16_t angle;
    uint16_t diag;  /* DIAAGC məlumatı */
    uint16_t errfl; /* ERRFL ≠ 0 olduqca hər cavabda EF qoyulur (oxunanda təmizlənir) */
} sensor_t;

static uint16_t with_parity(uint16_t v)
{
    v &= 0x7FFFu;
    unsigned c = 0u;
    for (uint16_t x = v; x; x &= (uint16_t)(x - 1u)) {
        c++;
    }
    return (uint16_t)(v | ((c & 1u) ? 0x8000u : 0u));
}

static uint16_t sensor_xfer(sensor_t *s, uint16_t tx)
{
    const uint16_t addr = s->prev & 0x3FFFu;
    uint16_t       d    = 0u;
    if (addr == AS5047_ANGLECOM) {
        d = s->angle;
    } else if (addr == AS5047_DIAAGC) {
        d = s->diag;
    } else if (addr == AS5047_ERRFL) {
        d       = s->errfl;
        s->errfl = 0u;
    }
    uint16_t r = (uint16_t)(d & 0x3FFFu);
    if (s->errfl != 0u || (addr == AS5047_ERRFL && d != 0u)) {
        r |= AS5047_EF;
    }
    s->prev = tx;
    return with_parity(r);
}

static bool as_tick(as5047_t *a, sensor_t *s, uint16_t *ang, int corrupt)
{
    uint16_t       tx[3], rx[3];
    const unsigned n = as5047_frames(a, tx);
    for (unsigned k = 0u; k < n; k++) {
        rx[k] = sensor_xfer(s, tx[k]);
    }
    if (corrupt >= 0 && (unsigned)corrupt < n) {
        rx[corrupt] ^= 0x0004u; /* bir bit -> paritet pozulur */
    }
    return as5047_result(a, rx, true, ang);
}

static void test_as5047(void)
{
    printf("[2] AS5047P\n");
    CHECK(as5047_cmd_read(AS5047_ANGLECOM) == 0xFFFFu);
    CHECK(as5047_cmd_read(AS5047_NOP) == 0xC000u);
    CHECK(as5047_cmd_read(AS5047_ERRFL) == 0x4001u);
    CHECK(as5047_cmd_read(AS5047_DIAAGC) == 0xFFFCu);
    CHECK(as5047_parity_ok(0xFFFFu) && !as5047_parity_ok(0x7FFFu));

    as5047_t a;
    sensor_t s = {0u, 1234u, AS5047_DIAG_LF | 0x40u, 0u};
    as5047_init(&a, 10u);
    uint16_t ang = 0u;
    CHECK(as_tick(&a, &s, &ang, -1) && ang == 1234u); /* ilk tik: diaqnostika + bucaq */
    CHECK(a.kind == 1u && a.mag_ok);
    int good = 1;
    for (int k = 0; k < 25; k++) { /* adi tiklər: təzə bucaq, gecikmə yoxdur */
        s.angle = (uint16_t)(100u * (unsigned)k + 7u);
        good &= as_tick(&a, &s, &ang, -1) && ang == s.angle;
    }
    CHECK(good);

    /* paritet xətası: bu tik etibarsız, sayılır, sonra bərpa */
    const uint32_t np = a.n_parity;
    CHECK(!as_tick(&a, &s, &ang, (int)a.diag_cnt == 0 ? 2 : 1) && a.n_parity == np + 1u);
    s.angle = 555u;
    CHECK(as_tick(&a, &s, &ang, -1) && ang == 555u);

    /* EF: sensor əvvəlki çərçivədə xəta görüb -> etibarsız, növbəti tik ERRFL oxuyur (təmizləyir) */
    s.errfl = 0x4u; /* PARERR: sensor host-un çərçivəsində paritet xətası görüb */
    CHECK(!as_tick(&a, &s, &ang, -1) && a.want_errfl);
    s.angle = 777u;
    CHECK(as_tick(&a, &s, &ang, -1) && ang == 777u && a.kind == 2u && a.last_errfl == 0x4u && !a.want_errfl);

    /* maqnit uzaqlaşdı: növbəti diaqnostikadan sonra bucaq etibarsız, düzələndə yenidən etibarlı */
    s.diag  = AS5047_DIAG_LF | AS5047_DIAG_MAGL;
    int bad = 0;
    for (int k = 0; k < 12; k++) {
        bad += !as_tick(&a, &s, &ang, -1);
    }
    CHECK(bad >= 2 && !a.mag_ok && a.n_mag >= 1u);
    s.diag = AS5047_DIAG_LF;
    int ok = 0;
    for (int k = 0; k < 12; k++) {
        ok += as_tick(&a, &s, &ang, -1);
    }
    CHECK(ok >= 1 && a.mag_ok);
    /* ofset kompensasiyası bitməyib (LF = 0) -> etibarsız */
    as5047_init(&a, 10u);
    s.diag = 0u;
    CHECK(!as_tick(&a, &s, &ang, -1));
    /* sensor yoxdur: MISO pull-up -> 0xFFFF (paritet düzgün, EF = 1) */
    as5047_init(&a, 10u);
    uint16_t       tx[3];
    const uint16_t ff[3] = {0xFFFFu, 0xFFFFu, 0xFFFFu};
    (void)as5047_frames(&a, tx);
    CHECK(!as5047_result(&a, ff, true, &ang));
    (void)as5047_frames(&a, tx);
    CHECK(!as5047_result(&a, ff, false, &ang) && a.n_spi == 1u); /* SPI vaxtında cavab vermədi */
}

static void test_step(void)
{
    printf("[3] STEP paketləri\n");
    const uint32_t W = 8400u * 3u / 5u, MINP = 48u, MINH = 24u;
    step_burst_t   b;
    int            ok = 1;
    for (uint32_t d = 1u; d < 3000u; d += (d < 300u ? 1u : 37u)) {
        const uint16_t n = step_plan(d, W, MINP, MINH, &b);
        const uint32_t period = (uint32_t)b.arr + 1u, high = period - b.ccr;
        ok &= n >= 1u && n <= d && n <= STEP_PLAN_MAX_RCR && b.rcr == n - 1u;
        ok &= period * n <= W * 9u / 10u;                     /* pəncərədə bitir           */
        ok &= period >= MINP && high >= MINH && b.ccr >= MINH; /* yuxarı/aşağı vaxtı, DIR qurulması */
    }
    CHECK(ok);
    CHECK(step_plan(0u, W, MINP, MINH, &b) == 0u);
    CHECK(step_plan(100000u, W, MINP, MINH, &b) == (W * 9u / 10u) / MINP); /* maksimum sürət */

    /* port məntiqi: hədəf sinusoidal hərəkət edir, çıxarılan addımlar hədəfi itirmədən izləyir */
    int32_t emitted = 0, max_lag = 0;
    for (int k = 0; k < 40000; k++) {
        const int32_t target = (int32_t)lround(50000.0 * sin(2.0 * 3.14159265358979323846 * k / 20000.0)); /* 20 kHz-də 1 Hz */
        const int32_t delta  = target - emitted;
        if (delta != 0) {
            const uint16_t n = step_plan((uint32_t)labs(delta), W, MINP, MINH, &b);
            emitted += delta > 0 ? (int32_t)n : -(int32_t)n;
        }
        if (labs(target - emitted) > max_lag) {
            max_lag = (int32_t)labs(target - emitted);
        }
    }
    printf("    1 Hz, ±50000 mikroaddım (maks. 15.7 k/s): maks. gecikmə %d mikroaddım\n", max_lag);
    CHECK(max_lag <= 1);
}

static void test_ntc_tmc(void)
{
    printf("[4] NTC, TMC2209\n");
    const ntc_cfg_t c = {10000.0f, 10000.0f, 25.0f, 3950.0f, 4095u};
    float           t = 0.0f;
    CHECK(ntc_temp(&c, 2048u, &t) && fabsf(t - 25.0f) < 0.1f);
    /* 85 °C: R = 10k·exp(B(1/T − 1/T0)) */
    const double r85 = 10000.0 * exp(3950.0 * (1.0 / 358.15 - 1.0 / 298.15));
    const uint16_t a85 = (uint16_t)lround(4095.0 * r85 / (r85 + 10000.0));
    CHECK(ntc_temp(&c, a85, &t) && fabsf(t - 85.0f) < 1.0f);
    CHECK(!ntc_temp(&c, 10u, &t) && !ntc_temp(&c, 4090u, &t)); /* qısa qapanma / qırıq */

    uint8_t f[8], q[4];
    tmc_read_req(q, 0u, TMC_GCONF);
    printf("    GCONF oxuma sorğusu: %02X %02X %02X %02X\n", q[0], q[1], q[2], q[3]);
    CHECK(q[0] == 0x05u && q[3] == tmc_crc8(q, 3u));
    tmc_write_frame(f, 0u, TMC_CHOPCONF, 0x10010053u);
    CHECK(f[2] == (0x6Cu | 0x80u) && f[3] == 0x10u && f[6] == 0x53u && f[7] == tmc_crc8(f, 7u));
    /* cavab: [05 FF reg d d d d crc] */
    uint8_t r[8] = {0x05u, 0xFFu, TMC_IFCNT, 0u, 0u, 0u, 0x2Au, 0u};
    r[7]         = tmc_crc8(r, 7u);
    uint32_t v   = 0u;
    CHECK(tmc_parse_reply(r, TMC_IFCNT, &v) && v == 0x2Au);
    r[6] ^= 1u;
    CHECK(!tmc_parse_reply(r, TMC_IFCNT, &v)); /* CRC */

    uint8_t cs;
    bool    vs;
    const float i1 = tmc_current(1.0f, 0.11f, &cs, &vs);
    CHECK(i1 <= 1.0f && i1 > 0.93f);
    const float i2 = tmc_current(0.3f, 0.11f, &cs, &vs);
    CHECK(vs && i2 <= 0.3f && i2 > 0.27f); /* kiçik cərəyan: vsense = 1 (incə addım) */
    const float i3 = tmc_current(5.0f, 0.11f, &cs, &vs);
    CHECK(cs == 31u && !vs && i3 < 2.0f); /* diapazondan böyük: maksimuma doyur */
    CHECK(tmc_mres(256) == 0u && tmc_mres(16) == 4u && tmc_mres(1) == 8u && tmc_mres(3) == 0xFFu);
    CHECK(((tmc_chopconf(4u, true) >> 24) & 0xFu) == 4u && (tmc_chopconf(4u, true) & (1u << 17)) != 0u);
}

/* ---- flash emulyasiyası: 1->0 proqramlama, silmə = 0xFF, qida kəsilməsi ---- */
#define EW 256u
typedef struct {
    uint32_t mem[2][EW];
    long     kill;   /* bu qədər söz əməliyyatından sonra "qida kəsilir" (-1 = yox) */
    unsigned n_ops;
} eflash_t;

static bool e_tick(eflash_t *e)
{
    e->n_ops++;
    if (e->kill == 0) {
        return false;
    }
    if (e->kill > 0) {
        e->kill--;
    }
    return true;
}

static bool e_erase(void *u, unsigned s)
{
    eflash_t *e = u;
    for (uint32_t k = 0u; k < EW; k++) {
        if (!e_tick(e)) { /* silmə ortada kəsildi: qalan sözlərin bir hissəsi qalır, bir hissəsi pozulur */
            for (; k < EW; k++) {
                if (rnd() & 1u) {
                    e->mem[s][k] = (rnd() & 1u) ? 0xFFFFFFFFu : e->mem[s][k] & rnd();
                }
            }
            return false;
        }
        e->mem[s][k] = 0xFFFFFFFFu;
    }
    return true;
}

static bool e_program(void *u, unsigned s, uint32_t off, const uint32_t *src, uint32_t n)
{
    eflash_t *e = u;
    for (uint32_t k = 0u; k < n; k++) {
        if (off + k >= EW) {
            return false;
        }
        if (!e_tick(e)) {
            e->mem[s][off + k] &= src[k] | rnd(); /* yarımçıq proqramlanmış söz */
            return false;
        }
        e->mem[s][off + k] &= src[k];
        if (e->mem[s][off + k] != src[k]) {
            return false; /* silinməmiş yerə yazı */
        }
    }
    return true;
}

static void e_init(eflash_t *e, ps_flash_t *fl)
{
    memset(e->mem, 0xFF, sizeof e->mem);
    e->kill     = -1;
    e->n_ops    = 0u;
    fl->user    = e;
    fl->base[0] = e->mem[0];
    fl->base[1] = e->mem[1];
    fl->words   = EW;
    fl->erase   = e_erase;
    fl->program = e_program;
}

static bool rec_is(const ps_t *ps, const uint32_t *d, uint32_t n)
{
    uint32_t        m;
    const uint32_t *p = ps_data(ps, &m);
    return p != NULL && m == n && memcmp(p, d, 4u * n) == 0;
}

static void make_rec(uint32_t *d, uint32_t n, uint32_t tag)
{
    for (uint32_t k = 0u; k < n; k++) {
        d[k] = tag * 0x9E3779B1u + k * 0x85EBCA6Bu;
    }
}

static void test_store(void)
{
    printf("[5] param_store\n");
    static eflash_t e;
    ps_flash_t      fl;
    ps_t            ps, ps2;
    uint32_t        d[64], prev[64];
    uint32_t        np = 0u;

    e_init(&e, &fl);
    CHECK(!ps_open(&ps, &fl) && ps_prepare_spare(&ps)); /* boş flash */
    int ok = 1;
    for (uint32_t i = 1u; i <= 300u; i++) { /* sektor 256 söz: çoxlu sektor dəyişməsi */
        const uint32_t n = 3u + rnd() % 40u;
        make_rec(d, n, i);
        ok &= ps_save(&ps, d, n);
        ok &= ps_open(&ps2, &fl) && rec_is(&ps2, d, n) && ps2.seq == i;
    }
    CHECK(ok);
    printf("    300 yazı: %u silmə (sektor 256 söz)\n", ps.n_erase);
    CHECK(ps.n_erase >= 20u && ps2.n_bad == 0u);

    /* boş qeyd (RESET_PARAMS) */
    CHECK(ps_save(&ps, d, 0u) && ps_open(&ps2, &fl) && ps2.rec_len == 0u);

    /* Qida kəsilməsi: yazının hər sözündə. Hər halda açılışda ya köhnə, ya yeni qeyd olmalıdır;
     * sonrakı SAVE işləməlidir. Həm "aktiv sektora əlavə", həm "o biri sektora keçid" halları yoxlanır. */
    int cases = 0, old_seen = 0, new_seen = 0;
    ok        = 1;
    for (uint32_t trial = 0u; trial < 120u; trial++) {
        e_init(&e, &fl);
        (void)ps_open(&ps, &fl);
        /* başlanğıc: aktiv sektor qismən dolu (trial-a görə müxtəlif) */
        const uint32_t pre = 1u + trial % 9u;
        for (uint32_t i = 0u; i < pre; i++) {
            np = 3u + rnd() % 45u;
            make_rec(prev, np, 1000u + i);
            (void)ps_save(&ps, prev, np);
        }
        const uint32_t n = 3u + rnd() % 45u;
        make_rec(d, n, 7777u + trial);
        /* uğurlu yazının neçə əməliyyat çəkdiyini ölç */
        static eflash_t probe;
        probe       = e;
        ps_flash_t pf = fl;
        pf.user       = &probe;
        pf.base[0]    = probe.mem[0];
        pf.base[1]    = probe.mem[1];
        ps_t pp;
        (void)ps_open(&pp, &pf);
        probe.n_ops = 0u;
        (void)ps_save(&pp, d, n);
        const unsigned total = probe.n_ops;

        for (unsigned kill = 0u; kill <= total; kill++) {
            static eflash_t w;
            w           = e;
            ps_flash_t wf = fl;
            wf.user       = &w;
            wf.base[0]    = w.mem[0];
            wf.base[1]    = w.mem[1];
            ps_t wp;
            (void)ps_open(&wp, &wf);
            w.kill        = (long)kill;
            const bool sv = ps_save(&wp, d, n);
            w.kill        = -1;
            ps_t r;
            (void)ps_open(&r, &wf); /* "yenidən açılış" */
            const bool is_old = rec_is(&r, prev, np);
            const bool is_new = rec_is(&r, d, n);
            ok &= is_old || is_new;
            ok &= !sv || is_new; /* uğur deyibsə yeni olmalıdır */
            old_seen += is_old;
            new_seen += is_new;
            /* kəsilmədən sonra növbəti SAVE işləməlidir */
            (void)ps_prepare_spare(&r);
            uint32_t d2[8];
            make_rec(d2, 8u, 4242u + kill);
            ok &= ps_save(&r, d2, 8u);
            ps_t r2;
            ok &= ps_open(&r2, &wf) && rec_is(&r2, d2, 8u);
            cases++;
        }
    }
    printf("    qida kəsilməsi: %d hal (köhnə qeyd qaldı %d, yeni qeyd %d), pozulmuş nəticə yoxdur\n", cases,
           old_seen, new_seen);
    CHECK(ok && cases > 3000 && old_seen > 0 && new_seen > 0);
}

/* ========================================================================= */
/* node_sys + can_node + motor_ctrl                                           */

static cp_frame_t sent[64];
static int        n_sent;
static void       capture(void *u, const cp_frame_t *f)
{
    (void)u;
    if (n_sent < 64) {
        sent[n_sent] = *f;
    }
    n_sent++;
}

typedef struct {
    mc_t        mc;
    cn_axis_t   ax;
    nsys_t      ns;
    cn_node_t   cn;
    nsys_meas_t meas;
} dcnode_t;

static void dc_ext_fault(void *u, uint32_t bits) { mc_external_fault(&((dcnode_t *)u)->mc, bits); }
static int  n_clear_hw;
static void dc_clear_hw(void *u)
{
    (void)u;
    n_clear_hw++;
}

static void dc_boot(dcnode_t *d, const ps_t *ps)
{
    memset(d, 0, sizeof *d);
    mc_config_t c;
    mc_default_config(&c);
    c.vbus_max = 32.0f;
    mc_init(&d->mc, &c);
    axis_dc_bind(&d->ax, &d->mc);
    const nsys_config_t nc = {CP_DEV_DC, 1u, true, 30u, 50u, 80.0f, 10.0f, 0.0f, 0.0f, NSYS_PERSIST_DC,
                              NSYS_N_PERSIST_DC, 0x010000u};
    const nsys_port_t   np = {d, dc_ext_fault, dc_clear_hw, NULL};
    nsys_init(&d->ns, &nc, &np, &d->ax);
    if (ps != NULL) {
        uint32_t        n;
        const uint32_t *p = ps_data(ps, &n);
        (void)nsys_load(&d->ns, p, n);
    }
    cn_init(&d->cn, nsys_node_id(&d->ns), nsys_axis(&d->ns), capture, NULL);
    nsys_attach(&d->ns, &d->cn);
    d->meas = (nsys_meas_t){24.0f, 40.0f, true, true, false, true};
}

static void dc_ms(dcnode_t *d, int ms)
{
    for (int k = 0; k < ms; k++) {
        mc_output_encoder_update(&d->mc, 1000u, true);
        cn_tick_1ms(&d->cn);
        nsys_tick_1ms(&d->ns, &d->meas);
        for (int j = 0; j < 20; j++) {
            (void)mc_isr(&d->mc, 0u, 0.0f, d->meas.vbus);
        }
    }
}

static int find_ack(uint8_t op, uint8_t *res)
{
    for (int k = 0; k < n_sent && k < 64; k++) {
        cp_ack_t a;
        if (cp_dec_ack(&sent[k], &a) && a.op == op) {
            *res = a.result;
            return 1;
        }
    }
    return 0;
}

static void cmd(dcnode_t *d, uint8_t op)
{
    const cp_cmd_t c = {op, CP_MODE_POSITION, 0};
    cp_frame_t     f;
    cp_enc_cmd(&f, d->cn.node_id, &c);
    n_sent = 0;
    cn_rx(&d->cn, &f);
}

static uint8_t preq(dcnode_t *d, bool wr, uint8_t par, int32_t val, int32_t *out)
{
    const cp_preq_t p = {wr, par, val};
    cp_frame_t      f;
    cp_enc_preq(&f, d->cn.node_id, &p);
    n_sent = 0;
    cn_rx(&d->cn, &f);
    cp_presp_t r = {0u, 0xEEu, 0};
    for (int k = 0; k < n_sent && k < 64; k++) {
        if (cp_dec_presp(&sent[k], &r)) {
            break;
        }
    }
    if (out != NULL) {
        *out = r.value;
    }
    return r.result;
}

static int32_t get(dcnode_t *d, uint8_t par)
{
    int32_t v = 0;
    (void)preq(d, false, par, 0, &v);
    return v;
}

static void save_main(dcnode_t *d, ps_t *ps)
{
    const uint32_t *pl;
    uint32_t        pn;
    if (nsys_save_take(&d->ns, &pl, &pn)) {
        nsys_save_done(&d->ns, ps_save(ps, pl, pn));
    }
}

static void test_node_dc(void)
{
    printf("[6] node_sys + can_node + motor_ctrl (DC)\n");
    static dcnode_t d;
    uint8_t         r = 0xEE;
    dc_boot(&d, NULL);

    /* hazır deyil -> ENABLE rədd */
    d.meas.hw_ready = false;
    dc_ms(&d, 2);
    cmd(&d, CP_CMD_ENABLE);
    CHECK(find_ack(CP_CMD_ENABLE, &r) && r == CP_ERR_STATE);
    d.meas.hw_ready = true;
    dc_ms(&d, 2);

    /* ENABLE: tormoz dərhal açılır, ACK yalnız 30 ms sonra (oynaq həqiqətən aktiv olanda) */
    cmd(&d, CP_CMD_ENABLE);
    CHECK(!find_ack(CP_CMD_ENABLE, &r) && nsys_brake_release(&d.ns) && d.mc.mode == MC_MODE_POSITION);
    CHECK((cn_state(&d.cn) & CP_ST_ENABLED) == 0u);
    cmd(&d, CP_CMD_ENABLE); /* master təkrar göndərir: ikinci ACK yoxdur, motor bir dəfə aktivləşir */
    CHECK(!find_ack(CP_CMD_ENABLE, &r));
    int t_ack = -1;
    for (int k = 1; k <= 40 && t_ack < 0; k++) {
        n_sent = 0;
        dc_ms(&d, 1);
        if (find_ack(CP_CMD_ENABLE, &r)) {
            t_ack = k;
        }
    }
    printf("    ENABLE ACK %d ms sonra (tormozun açılma vaxtı 30 ms), nəticə %u\n", t_ack, r);
    CHECK(t_ack >= 29 && t_ack <= 31 && r == CP_OK && (cn_state(&d.cn) & CP_ST_ENABLED) != 0u);

    /* işləyərkən: SAVE, REBOOT, model parametri -> rədd */
    cmd(&d, CP_CMD_SAVE);
    CHECK(find_ack(CP_CMD_SAVE, &r) && r == CP_ERR_STATE);
    cmd(&d, CP_CMD_REBOOT);
    CHECK(find_ack(CP_CMD_REBOOT, &r) && r == CP_ERR_STATE);
    CHECK(preq(&d, true, CP_PAR_R, 1500, NULL) == CP_ERR_ARG);
    CHECK(preq(&d, true, CP_PAR_VEL_MAX, 4500, NULL) == CP_OK); /* canlı parametr */

    /* DISABLE: tormoz dərhal bağlanır, motor 50 ms yükü saxlayır, sonra söndürülür */
    cmd(&d, CP_CMD_DISABLE);
    CHECK(!nsys_brake_release(&d.ns) && d.mc.mode == MC_MODE_POSITION && (cn_state(&d.cn) & CP_ST_ENABLED) == 0u);
    dc_ms(&d, 49);
    CHECK(d.mc.mode == MC_MODE_POSITION);
    dc_ms(&d, 2);
    CHECK(d.mc.mode == MC_MODE_DISABLED && d.ns.st == NS_OFF);

    /* aktivləşmə zamanı sürücü xətası: dərhal söndür, tormozla, ENABLE ACK = FAULT */
    cmd(&d, CP_CMD_ENABLE);
    dc_ms(&d, 10);
    n_sent              = 0;
    d.meas.driver_fault = true;
    dc_ms(&d, 2); /* 1-ci ms: node_sys xətanı qoyur, 2-ci: can_node gözləyən ENABLE-a FAULT cavabı verir */
    CHECK(find_ack(CP_CMD_ENABLE, &r) && r == CP_ERR_FAULT);
    CHECK(d.mc.mode == MC_MODE_DISABLED && !nsys_brake_release(&d.ns) && (d.mc.fault & MC_FAULT_DRIVER) != 0u);
    cmd(&d, CP_CMD_CLEAR_FAULT); /* şərt davam edir -> yenidən qoyulur */
    dc_ms(&d, 1);
    CHECK((d.mc.fault & MC_FAULT_DRIVER) != 0u && n_clear_hw == 1);
    d.meas.driver_fault = false;
    cmd(&d, CP_CMD_CLEAR_FAULT);
    dc_ms(&d, 1);
    CHECK(d.mc.fault == 0u);

    /* temperatur: 85 > 80 -> OVERTEMP; 75-də (histerezis 10) təmizləmək olmur, 65-də olur */
    d.meas.temp_c = 85.0f;
    dc_ms(&d, 1);
    CHECK((d.mc.fault & MC_FAULT_OVERTEMP) != 0u);
    d.meas.temp_c = 75.0f;
    cmd(&d, CP_CMD_CLEAR_FAULT);
    dc_ms(&d, 1);
    CHECK((d.mc.fault & MC_FAULT_OVERTEMP) != 0u);
    d.meas.temp_c = 65.0f;
    cmd(&d, CP_CMD_CLEAR_FAULT);
    dc_ms(&d, 1);
    CHECK(d.mc.fault == 0u && get(&d, CP_PAR_TEMP) == 650);
    /* sensor qırıq: OVERTEMP + SYS_FLAGS */
    d.meas.temp_ok = false;
    dc_ms(&d, 1);
    CHECK((d.mc.fault & MC_FAULT_OVERTEMP) != 0u && (get(&d, CP_PAR_SYS_FLAGS) & CP_SYS_TEMP_SENSOR) != 0);
    CHECK(get(&d, CP_PAR_TEMP) == INT32_MIN);
    d.meas.temp_ok = true;
    cmd(&d, CP_CMD_CLEAR_FAULT);
    dc_ms(&d, 1);
    CHECK(d.mc.fault == 0u);

    /* nüvənin 20 kHz-lik Vbus yoxlaması: 33 V > vbus_max 32 V */
    d.meas.vbus = 33.0f;
    dc_ms(&d, 1);
    CHECK((d.mc.fault & MC_FAULT_OVERVOLTAGE) != 0u && get(&d, CP_PAR_VBUS) == 33000);
    d.meas.vbus = 24.0f;
    cmd(&d, CP_CMD_CLEAR_FAULT);
    dc_ms(&d, 1);
    CHECK(d.mc.fault == 0u);

    /* parametrlər: diapazon, çarpaz şərtlər, yalnız oxu */
    CHECK(preq(&d, true, CP_PAR_I_MAX, 7000, NULL) == CP_ERR_ARG);    /* > i_trip 6 A */
    CHECK(preq(&d, true, CP_PAR_POS_MIN, 20000, NULL) == CP_ERR_ARG); /* ≥ pos_max 180° */
    CHECK(preq(&d, true, CP_PAR_VBUS, 1, NULL) == CP_ERR_ARG);
    CHECK(preq(&d, true, CP_PAR_OUT_DIR, 2, NULL) == CP_ERR_ARG);
    CHECK(preq(&d, true, CP_PAR_NODE_ID, 127, NULL) == CP_ERR_ARG);
    CHECK(preq(&d, false, CP_PAR_ISR_LOAD, 0, NULL) == CP_ERR_UNSUPPORTED); /* port statistikası yoxdur */
    CHECK(get(&d, CP_PAR_OUT_RAW) == 1000);
    CHECK(get(&d, CP_PAR_FW_VERSION) == 0x010000);
    CHECK(preq(&d, false, CP_PAR_BL_FRIC, 0, NULL) == CP_ERR_UNSUPPORTED); /* kompensasiya söndürülüb */

    /* motor modeli -> gainlər yenidən hesablanır */
    const float kp_i0 = d.mc.kp_i;
    CHECK(preq(&d, true, CP_PAR_L, 2000, NULL) == CP_OK && fabsf(d.mc.kp_i - 2.0f * kp_i0) < 1e-4f * kp_i0);
    int32_t v = 0;
    CHECK(preq(&d, true, CP_PAR_R, 1500, &v) == CP_OK && v == 1500);
    CHECK(preq(&d, true, CP_PAR_KT, 62000, &v) == CP_OK && v == 62000);
    CHECK(preq(&d, true, CP_PAR_GEAR, 121000, &v) == CP_OK && v == 121000 && fabsf(d.mc.cfg.gear_ratio - 121.0f) < 1e-3f);
    CHECK(preq(&d, true, CP_PAR_J_LOAD, 25000000, &v) == CP_OK && v == 25000000);
    CHECK(preq(&d, true, CP_PAR_I_TRIP, 12000, NULL) == CP_OK && preq(&d, true, CP_PAR_I_MAX, 7000, NULL) == CP_OK);
    CHECK(preq(&d, true, CP_PAR_POS_MAX, 27000, NULL) == CP_OK && preq(&d, true, CP_PAR_POS_MIN, 20000, NULL) == CP_OK);
    /* model dəyişəndə nüvə yenidən qurulur, çıxış encoderi növbəti oxunuşa qədər etibarsızdır */
    CHECK(preq(&d, true, CP_PAR_OUT_ZERO, -1, NULL) == CP_ERR_ARG);
    dc_ms(&d, 1);
    CHECK(preq(&d, true, CP_PAR_OUT_ZERO, -1, &v) == CP_OK && v == 1000); /* "indiki yer 0°" */
    CHECK(preq(&d, true, CP_PAR_OUT_DIR, -1, NULL) == CP_OK && preq(&d, true, CP_PAR_MOTOR_DIR, -1, NULL) == CP_OK);
    CHECK(preq(&d, true, CP_PAR_BACKLASH, 50, NULL) == CP_OK);
    CHECK(preq(&d, true, CP_PAR_BL_FRIC, 230, NULL) == CP_OK && preq(&d, true, CP_PAR_BL_KEEP, 410, NULL) == CP_OK);
    CHECK(preq(&d, true, CP_PAR_TEMP_MAX, 700, NULL) == CP_OK && preq(&d, true, CP_PAR_BRAKE_REL, 40, NULL) == CP_OK);
    CHECK(preq(&d, true, CP_PAR_NODE_ID, 9, NULL) == CP_OK && d.cn.node_id == 1u); /* yalnız açılışdan sonra */
    CHECK(preq(&d, true, CP_PAR_BW_POS, 12500, NULL) == CP_OK);

    /* SAVE: ACK yazı bitəndə; təkrar SAVE dəyişiklik yoxdursa dərhal OK, yazmadan */
    static eflash_t e;
    ps_flash_t      fl;
    ps_t            ps;
    e_init(&e, &fl);
    (void)ps_open(&ps, &fl);
    cmd(&d, CP_CMD_SAVE);
    CHECK(!find_ack(CP_CMD_SAVE, &r) && (get(&d, CP_PAR_SYS_FLAGS) & CP_SYS_SAVE_BUSY) != 0);
    cmd(&d, CP_CMD_ENABLE); /* SAVE gedərkən aktivləşmək olmaz */
    CHECK(find_ack(CP_CMD_ENABLE, &r) && r == CP_ERR_STATE);
    cmd(&d, CP_CMD_SAVE); /* master-in təkrarı: ikinci ACK yox */
    CHECK(!find_ack(CP_CMD_SAVE, &r));
    save_main(&d, &ps);
    n_sent = 0;
    dc_ms(&d, 1);
    CHECK(find_ack(CP_CMD_SAVE, &r) && r == CP_OK && ps.n_write == 1u);
    cmd(&d, CP_CMD_SAVE);
    CHECK(find_ack(CP_CMD_SAVE, &r) && r == CP_OK && ps.n_write == 1u);
    const uint32_t n_saved = d.ns.payload_n;
    printf("    SAVE: %u söz (%u parametr), təkrar SAVE yazmadan OK\n", n_saved, (n_saved - 3u) / 2u);

    /* "yenidən açılış": default nüvə + flash-dakı qeyd = əvvəlki parametrlər */
    static dcnode_t d2;
    ps_t            ps2;
    CHECK(ps_open(&ps2, &fl));
    dc_boot(&d2, &ps2);
    dc_ms(&d2, 2);
    const uint8_t pars[] = {CP_PAR_R, CP_PAR_L, CP_PAR_KT, CP_PAR_GEAR, CP_PAR_J_LOAD, CP_PAR_I_TRIP,
                            CP_PAR_I_MAX, CP_PAR_POS_MIN, CP_PAR_POS_MAX, CP_PAR_OUT_ZERO, CP_PAR_OUT_DIR,
                            CP_PAR_MOTOR_DIR, CP_PAR_VEL_MAX, CP_PAR_BACKLASH, CP_PAR_BL_FRIC, CP_PAR_BL_KEEP,
                            CP_PAR_TEMP_MAX, CP_PAR_BRAKE_REL, CP_PAR_BW_POS};
    int same = 1;
    for (unsigned k = 0u; k < sizeof pars; k++) {
        const int32_t a = get(&d, pars[k]), b = get(&d2, pars[k]);
        if (a != b) {
            printf("    fərq: 0x%02X %d != %d\n", pars[k], a, b);
            same = 0;
        }
    }
    CHECK(same);
    CHECK(d2.cn.node_id == 9u && fabsf(d2.mc.kp_i - d.mc.kp_i) < 1e-6f && fabsf(d2.mc.kp_v - d.mc.kp_v) < 1e-6f);
    CHECK((get(&d2, CP_PAR_SYS_FLAGS) & (CP_SYS_PARAMS_LOADED | CP_SYS_PARAMS_REJECT)) == CP_SYS_PARAMS_LOADED);
    cmd(&d2, CP_CMD_SAVE); /* açılışdan sonra flash ilə eynidir */
    CHECK(find_ack(CP_CMD_SAVE, &r) && r == CP_OK);
    /* yeni açılışda tormoz vaxtı da gəlib: ENABLE ACK 40 ms */
    cmd(&d2, CP_CMD_ENABLE);
    int t2 = -1;
    for (int k = 1; k <= 60 && t2 < 0; k++) {
        n_sent = 0;
        dc_ms(&d2, 1);
        if (find_ack(CP_CMD_ENABLE, &r)) {
            t2 = k;
        }
    }
    CHECK(t2 >= 39 && t2 <= 41 && r == CP_OK);
    cmd(&d2, CP_CMD_DISABLE);
    dc_ms(&d2, 60);

    /* REBOOT: ACK dərhal, reset 20 ms sonra */
    cmd(&d2, CP_CMD_REBOOT);
    CHECK(find_ack(CP_CMD_REBOOT, &r) && r == CP_OK && !nsys_reboot_due(&d2.ns));
    dc_ms(&d2, 19);
    CHECK(!nsys_reboot_due(&d2.ns));
    dc_ms(&d2, 1);
    CHECK(nsys_reboot_due(&d2.ns));

    /* RESET_PARAMS -> növbəti açılışda default-lar */
    static dcnode_t d3;
    dc_boot(&d3, &ps2);
    dc_ms(&d3, 1);
    cmd(&d3, CP_CMD_RESET_PARAMS);
    save_main(&d3, &ps2);
    n_sent = 0;
    dc_ms(&d3, 1);
    CHECK(find_ack(CP_CMD_RESET_PARAMS, &r) && r == CP_OK);
    static dcnode_t d4;
    ps_t            ps3;
    (void)ps_open(&ps3, &fl);
    dc_boot(&d4, &ps3);
    CHECK(get(&d4, CP_PAR_R) == 2000 && d4.cn.node_id == 1u && get(&d4, CP_PAR_OUT_DIR) == 1);

    /* başqa lövhənin qeydi (dev_type fərqli) yüklənmir */
    uint32_t bad[5] = {NSYS_FMT_MAGIC, CP_DEV_STEPPER, 1u, CP_PAR_R, 999u};
    static dcnode_t d5;
    dc_boot(&d5, NULL);
    CHECK(!nsys_load(&d5.ns, bad, 5u) && (get(&d5, CP_PAR_SYS_FLAGS) & CP_SYS_PARAMS_REJECT) != 0 &&
          get(&d5, CP_PAR_R) == 2000);
}

/* ---- step lövhəsi: node_sys Vbus yoxlaması (debounce), reconfigure ---- */
typedef struct {
    sc_t        sc;
    cn_axis_t   ax;
    nsys_t      ns;
    cn_node_t   cn;
    nsys_meas_t meas;
} stnode_t;
static void st_ext_fault(void *u, uint32_t bits) { sc_external_fault(&((stnode_t *)u)->sc, bits); }

static void test_node_step(void)
{
    printf("[7] node_sys + stepper_ctrl\n");
    static stnode_t s;
    memset(&s, 0, sizeof s);
    sc_config_t c;
    sc_default_config(&c);
    sc_init(&s.sc, &c);
    axis_stepper_bind(&s.ax, &s.sc);
    const nsys_config_t nc = {CP_DEV_STEPPER, 5u, false, 0u, 0u, 80.0f, 10.0f, 10.0f, 32.0f, NSYS_PERSIST_STEP,
                              NSYS_N_PERSIST_STEP, 1u};
    const nsys_port_t   np = {&s, st_ext_fault, NULL, NULL};
    nsys_init(&s.ns, &nc, &np, &s.ax);
    cn_init(&s.cn, 5u, nsys_axis(&s.ns), capture, NULL);
    nsys_attach(&s.ns, &s.cn);
    s.meas = (nsys_meas_t){24.0f, 30.0f, true, true, false, true};
    nsys_tick_1ms(&s.ns, &s.meas);

    /* tormoz yoxdur: ENABLE ACK dərhal */
    const cp_cmd_t en = {CP_CMD_ENABLE, CP_MODE_POSITION, 0};
    cp_frame_t     f;
    cp_enc_cmd(&f, 5u, &en);
    n_sent = 0;
    cn_rx(&s.cn, &f);
    uint8_t r = 0xEE;
    CHECK(find_ack(CP_CMD_ENABLE, &r) && r == CP_OK && s.sc.enabled);

    /* Vbus 4 ms aşağı: hələ xəta yox (debounce 5 ms); 5-ci ms-də UNDERVOLTAGE */
    s.meas.vbus = 8.0f;
    for (int k = 0; k < 4; k++) {
        nsys_tick_1ms(&s.ns, &s.meas);
    }
    CHECK(s.sc.fault == 0u && s.sc.enabled);
    nsys_tick_1ms(&s.ns, &s.meas);
    CHECK((s.sc.fault & SC_FAULT_UNDERVOLTAGE) != 0u && !s.sc.enabled);
    s.meas.vbus = 40.0f;
    for (int k = 0; k < 5; k++) {
        nsys_tick_1ms(&s.ns, &s.meas);
    }
    CHECK((s.sc.fault & SC_FAULT_OVERVOLTAGE) != 0u);

    /* reconfigure: açıq döngüdə məlum mövqe saxlanılır, mikroaddım dəyişir */
    s.sc.sp_pos = 1.25f;
    CHECK(s.ax.set_param(s.ax.ctx, CP_PAR_MICROSTEPS, 32) && s.sc.cfg.microsteps == 32 && s.sc.sp_pos == 1.25f);
    CHECK(!s.ax.set_param(s.ax.ctx, CP_PAR_MICROSTEPS, 24)); /* 2-nin qüvvəti deyil */
    CHECK((s.sc.fault & SC_FAULT_OVERVOLTAGE) != 0u);       /* xəta reconfigure ilə itmir */
}

int main(void)
{
    printf("test_platform: node platformasının portativ hissələri\n");
    test_calc();
    test_as5047();
    test_step();
    test_ntc_tmc();
    test_store();
    test_node_dc();
    test_node_step();
    printf("\n%d keçdi, %d uğursuz\n", n_ok, n_fail);
    return n_fail == 0 ? 0 : 1;
}
