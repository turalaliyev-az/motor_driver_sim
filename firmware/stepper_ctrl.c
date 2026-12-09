#include "stepper_ctrl.h"
#include "traj.h"

#include <math.h>
#include <string.h>

#define SC_TWO_PI 6.28318530718f
#define SC_DEG    0.01745329252f

static void sc_fault(sc_t *s, uint32_t f)
{
    s->fault |= f;
    s->enabled   = false;
    s->streaming = false;
    s->stopping  = false;
}

static int32_t wrap_half(int32_t d, int32_t cpr)
{
    if (d >= cpr / 2) {
        d -= cpr;
    } else if (d < -(cpr / 2)) {
        d += cpr;
    }
    return d;
}

static float clamp_pos(const sc_t *s, float p)
{
    if (p < s->cfg.pos_min) {
        return s->cfg.pos_min;
    }
    if (p > s->cfg.pos_max) {
        return s->cfg.pos_max;
    }
    return p;
}

void sc_default_config(sc_config_t *c)
{
    memset(c, 0, sizeof *c);
    c->f_isr_hz          = 20000.0f;
    c->pos_div           = 20u;
    c->steps_per_rev     = 200;
    c->microsteps        = 16;
    c->gear_ratio        = 5.0f;
    c->dir               = 1;
    c->out_cpr           = 16384;
    c->out_zero          = 0;
    c->out_dir           = 1;
    c->vel_max           = 360.0f * SC_DEG;
    c->acc_max           = 1440.0f * SC_DEG;
    c->acc_stop          = 2880.0f * SC_DEG;
    c->pos_min           = -3600.0f * SC_DEG;
    c->pos_max           = 3600.0f * SC_DEG;
    c->i_run             = 1.5f;
    c->following_err_max = 5.0f * SC_DEG;
    c->corr_max          = 5.0f * SC_DEG;
    c->bw_corr_hz        = 2.0f;
    c->backlash          = 0.0f;
    c->bl_learn          = 0.7f;
    c->feedback          = SC_FB_OPEN;
}

void sc_init(sc_t *s, const sc_config_t *cfg)
{
    memset(s, 0, sizeof *s);
    s->cfg = *cfg;
    if (s->cfg.pos_div == 0u) {
        s->cfg.pos_div = 1u;
    }
    s->ts_isr        = 1.0f / s->cfg.f_isr_hz;
    s->ts_pos        = s->ts_isr * (float)s->cfg.pos_div;
    s->rad_per_ustep = SC_TWO_PI / ((float)s->cfg.steps_per_rev * (float)s->cfg.microsteps *
                                    s->cfg.gear_ratio);
    s->k_corr        = SC_TWO_PI * s->cfg.bw_corr_hz;
    sc_backlash_setup(s);
}

bool sc_reconfigure(sc_t *s)
{
    if (s->enabled) {
        return false;
    }
    sc_config_t    c     = s->cfg;
    const uint32_t fault = s->fault;
    const float    pos   = s->sp_pos;
    if (s->bl.b0 > 0.0f) {
        c.backlash = s->bl.b_est;
    }
    sc_init(s, &c);
    s->fault  = fault;
    s->sp_pos = pos;
    s->target = pos;
    return true;
}

void sc_backlash_setup(sc_t *s)
{
    bl_init(&s->bl, s->cfg.backlash, s->cfg.bl_learn);
    /* yoxlama (yalnız DUAL-da işləyir): boşluğun 10%-i, amma çıxış encoderinin 4 LSB-sindən az deyil */
    s->bl.probe_thr = fmaxf(0.1f * s->bl.b0, 4.0f * SC_TWO_PI / (float)s->cfg.out_cpr);
}

float sc_get_position(const sc_t *s)
{
    if (s->cfg.feedback == SC_FB_DUAL && s->out_valid) {
        return s->pos_out;
    }
    return s->sp_pos;
}

bool sc_is_moving(const sc_t *s)
{
    return s->enabled && !s->streaming && (s->sp_vel != 0.0f || s->sp_pos != s->target);
}

void sc_enable(sc_t *s)
{
    if (s->fault != 0u || s->enabled) {
        return;
    }
    if (s->cfg.feedback == SC_FB_DUAL && !s->out_valid) {
        sc_fault(s, SC_FAULT_OUT_ENCODER);
        return;
    }
    /* Hizalama: cari mikroaddımı cari mövqeyə bağla. Çıxış encoderi varsa o,
     * yoxdursa son məlum komanda mövqeyi (açılışda 0 — homing lazımdır). */
    s->pos_ref   = s->out_valid ? s->pos_out : s->sp_pos;
    s->ustep_ref = s->ustep;
    s->sp_pos    = s->pos_ref;
    s->sp_vel    = 0.0f;
    s->target    = s->pos_ref;
    s->corr      = 0.0f;
    bl_reset(&s->bl);
    s->streaming = false;
    s->stopping  = false;
    s->enabled   = true;
}

void sc_disable(sc_t *s)
{
    s->enabled   = false;
    s->streaming = false;
    s->stopping  = false;
}

void sc_external_fault(sc_t *s, uint32_t bits)
{
    if (bits != 0u) {
        sc_fault(s, bits);
    }
}

void sc_clear_faults(sc_t *s)
{
    if (!s->enabled) {
        s->fault = 0u;
    }
}

void sc_set_position(sc_t *s, float pos_rad)
{
    s->streaming = false;
    s->stopping  = false;
    s->target    = clamp_pos(s, pos_rad);
}

void sc_set_stream(sc_t *s, float pos_rad, float vel_rad_s)
{
    const float p = clamp_pos(s, pos_rad);
    s->st_pos     = p;
    s->st_vel     = (p == pos_rad) ? vel_rad_s : 0.0f;
    s->streaming  = true;
    s->stopping   = false;
}

void sc_quick_stop(sc_t *s)
{
    s->streaming = false;
    s->stopping  = true;
    s->target    = clamp_pos(s, traj_stop_point(s->sp_pos, s->sp_vel, s->cfg.acc_stop));
}

bool sc_pos_tick_next(const sc_t *s)
{
    return s->tick == 0u;
}

void sc_output_encoder_update(sc_t *s, uint16_t raw, bool valid)
{
    const sc_config_t *c = &s->cfg;
    if (!valid) {
        s->out_valid = false;
        return;
    }
    const int32_t r = (int32_t)raw % c->out_cpr;
    if (!s->o_init) {
        s->o_count = c->out_zero + wrap_half(r - c->out_zero, c->out_cpr);
        s->o_init  = true;
    } else {
        s->o_count += wrap_half(r - (int32_t)s->o_last_raw, c->out_cpr);
    }
    s->o_last_raw = (uint16_t)r;
    s->pos_out    = (float)((s->o_count - c->out_zero) * c->out_dir) * (SC_TWO_PI / (float)c->out_cpr);
    s->out_valid  = true;
}

static void position_update(sc_t *s)
{
    const sc_config_t *c = &s->cfg;

    if (s->streaming) {
        s->sp_pos = s->st_pos;
        s->sp_vel = s->st_vel;
        s->target = s->st_pos;
    } else {
        const float acc = s->stopping ? c->acc_stop : c->acc_max;
        if (traj_step(&s->sp_pos, &s->sp_vel, s->target, c->vel_max, acc, s->ts_pos)) {
            s->stopping = false;
        }
    }

    if (c->feedback == SC_FB_DUAL) {
        if (!s->out_valid) {
            sc_fault(s, SC_FAULT_OUT_ENCODER);
            return;
        }
        const float e = s->sp_pos - s->pos_out;
        if (fabsf(e) > c->following_err_max) {
            sc_fault(s, SC_FAULT_FOLLOWING); /* itən addım və ya ilişmə */
            return;
        }
        float eo = e; /* ölü zona: motor_ctrl.c-dəki kimi */
        if (s->bl.b0 > 0.0f) {
            const float db = 0.6f * SC_TWO_PI / (float)c->out_cpr;
            eo             = (eo > db) ? eo - db : ((eo < -db) ? eo + db : 0.0f);
        }
        s->corr += s->k_corr * eo * s->ts_pos;
        if (fabsf(s->corr) > c->corr_max) {
            sc_fault(s, SC_FAULT_CORR_LIMIT);
            return;
        }
    }
    {
        const bool  dual = c->feedback == SC_FB_DUAL;
        const float oe   = dual ? s->pos_out - s->sp_pos : 0.0f;
        (void)bl_step(&s->bl, s->sp_pos, dual ? &s->corr : NULL, dual ? &oe : NULL, 0.0f, s->ts_pos);
    }
}

int32_t sc_isr(sc_t *s)
{
    const uint32_t phase = s->tick;
    s->tick              = (phase + 1u >= s->cfg.pos_div) ? 0u : phase + 1u;

    if (!s->enabled) {
        return s->ustep; /* sürücü EN pini ilə söndürülməlidir */
    }
    if (phase == 0u) {
        position_update(s);
        if (!s->enabled) {
            return s->ustep;
        }
    }

    /* 1 ms-lik addımlar arasında addımları bərabər payla */
    const float p = s->sp_pos + s->sp_vel * ((float)phase * s->ts_isr) + s->corr + s->bl.off;
    s->ustep      = s->ustep_ref +
               (int32_t)s->cfg.dir * (int32_t)lroundf((p - s->pos_ref) / s->rad_per_ustep);
    return s->ustep;
}
