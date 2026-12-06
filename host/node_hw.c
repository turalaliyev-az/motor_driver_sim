#include "node_hw.h"

#include <math.h>
#include <string.h>

#include "axis_dc.h"
#include "axis_stepper.h"

#define PI_D      3.14159265358979323846
#define DEG       (PI_D / 180.0)
#define OUT_NOISE (0.01 * DEG) /* çıxış encoderinin səs-küyü */
#define I_NOISE   0.01         /* A, cərəyan ölçməsi          */

const nhw_def_t NHW_ARM[NHW_ARM_N] = {
    {NHW_DC, MC_FB_DUAL, "J1 DC"},           {NHW_DC, MC_FB_DUAL, "J2 DC"},
    {NHW_DC, MC_FB_DUAL, "J3 DC"},           {NHW_DC, MC_FB_DUAL, "J4 DC"},
    {NHW_STEP, SC_FB_OPEN, "J5 step (açıq)"}, {NHW_STEP, SC_FB_DUAL, "J6 step+enc"},
    {NHW_GRIP, SC_FB_OPEN, "J7 tutucu"},
};

/* --- səs-küy (bus_sim.c ilə eyni generator) --- */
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

static void config_firmware(nhw_t *n, float i_max, bool bl_comp, int fb)
{
    if (n->kind == NHW_DC) {
        mc_config_t cfg;
        mc_default_config(&cfg);
        cfg.R          = (float)n->pl.R;
        cfg.L          = (float)n->pl.L;
        cfg.Kt         = (float)n->pl.Kt;
        cfg.J_motor    = (float)n->pl.Jm;
        cfg.J_load     = (float)n->pl.JL;
        cfg.gear_ratio = (float)n->pl.N;
        cfg.feedback   = (mc_feedback_t)fb;
        if (i_max > 0.0f) {
            cfg.i_max  = i_max;
            cfg.i_trip = 2.0f * i_max;
        }
        /* boşluq: reduktorun pasportundakı qiymət; ikili döngü onu işləyərkən dəqiqləşdirir */
        cfg.backlash = bl_comp ? (float)n->pl.backlash : 0.0f;
        mc_init(&n->mc, &cfg);
        axis_dc_bind(&n->axis, &n->mc);
    } else {
        sc_config_t cfg;
        sc_default_config(&cfg);
        cfg.steps_per_rev = 200;
        cfg.microsteps    = (int32_t)n->sp.microsteps;
        cfg.gear_ratio    = (float)n->sp.N;
        cfg.i_run         = (float)n->sp.I;
        cfg.vel_max       = (float)(720.0 * DEG);
        cfg.feedback      = (sc_feedback_t)fb;
        cfg.backlash      = (bl_comp && n->kind != NHW_GRIP) ? (float)n->sp.backlash : 0.0f;
        if (n->kind == NHW_GRIP) {
            cfg.vel_max = (float)(1800.0 * DEG); /* 40 mm/s */
            cfg.pos_min = (float)(-90.0 * DEG);  /* -2 mm  */
            cfg.pos_max = (float)(1890.0 * DEG); /* 42 mm  */
        }
        sc_init(&n->sc, &cfg);
        axis_stepper_bind(&n->axis, &n->sc);
    }
}

void nhw_init(nhw_t *n, int idx, const nhw_def_t *d, bool bl_comp, nhw_send_fn send, void *user)
{
    memset(n, 0, sizeof *n);
    n->kind      = d->kind;
    n->isr_phase = (unsigned)(7 * idx + 3) % NHW_ISR_DIV;
    if (n->kind == NHW_DC) {
        plant_default(&n->pl);
    } else {
        stepper_plant_default(&n->sp);
        if (n->kind == NHW_GRIP) {
            /* NEMA17 birbaşa T8 vintə (8 mm/dövr): yük = barmaq arabaları, kiçik ətalət,
             * vint-qayka sürtünməsi; boşluq 0.2° ≈ 4 µm barmaq yolu */
            n->sp.N        = 1.0;
            n->sp.backlash = 0.2 * DEG;
            n->sp.JL       = 2e-5;
            n->sp.Tc_L     = 0.02;
            n->sp.Ts_L     = 0.03;
            n->sp.b_L      = 1e-4;
        }
    }
    config_firmware(n, 0.0f, bl_comp, d->fb);
    cn_init(&n->node, (uint8_t)(idx + 1), &n->axis, send, user);
}

void nhw_reconfigure(nhw_t *n, float i_max, bool bl_comp)
{
    const int fb = (n->kind == NHW_DC) ? (int)n->mc.cfg.feedback : (int)n->sc.cfg.feedback;
    config_firmware(n, i_max, bl_comp, fb);
}

bool nhw_rx_push(nhw_t *n, const cp_frame_t *f)
{
    const unsigned nx = (n->rx_h + 1u) % NHW_RXQ;
    if (nx == n->rx_t) {
        n->n_rx_ovf++;
        return false;
    }
    n->rx[n->rx_h] = *f;
    n->rx_h        = nx;
    return true;
}

static void rx_drain(nhw_t *n)
{
    while (n->rx_t != n->rx_h) {
        cn_rx(&n->node, &n->rx[n->rx_t]);
        n->rx_t = (n->rx_t + 1u) % NHW_RXQ;
    }
}

static void node_isr(nhw_t *n)
{
    if (n->kind == NHW_DC) {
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

static void maybe_isr(nhw_t *n)
{
    if (n->k % NHW_ISR_DIV == n->isr_phase) {
        node_isr(n);
    }
    n->k++;
}

void nhw_phys_step(nhw_t *n)
{
    maybe_isr(n);
    if (n->kind == NHW_DC) {
        plant_step(&n->pl, n->V, NHW_DT);
    } else {
        stepper_plant_step(&n->sp, NHW_DT);
    }
}

double nhw_phys_step_ext(nhw_t *n, double th_L, double w_L)
{
    maybe_isr(n);
    if (n->kind == NHW_DC) {
        if (n->brake && n->mc.mode == MC_MODE_DISABLED) {
            const double th = n->pl.th_m;
            const double Tg = plant_step_motor(&n->pl, 0.0, th_L, w_L, NHW_DT);
            n->pl.th_m      = th; /* tormoz: motor valı tərpənmir */
            n->pl.w_m       = 0.0;
            return Tg;
        }
        return plant_step_motor(&n->pl, n->V, th_L, w_L, NHW_DT);
    }
    return stepper_plant_step_motor(&n->sp, th_L, w_L, NHW_DT);
}

double nhw_out_pos(const nhw_t *n)
{
    return n->kind == NHW_DC ? n->pl.th_L : n->sp.th_L;
}

bool nhw_powered(const nhw_t *n)
{
    return n->kind == NHW_DC ? n->mc.mode != MC_MODE_DISABLED : n->sc.enabled;
}

uint8_t nhw_state(const nhw_t *n)
{
    return cn_state(&n->node);
}
