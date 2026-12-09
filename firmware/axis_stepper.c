#include "axis_stepper.h"

#include <math.h>
#include <stddef.h>

#include "axis_param.h"

static bool st_enable(void *c)
{
    sc_t *s = c;
    sc_enable(s);
    return s->enabled;
}
static void st_disable(void *c) { sc_disable(c); }
static void st_stream(void *c, float pos, float vel) { sc_set_stream(c, pos, vel); }
static bool st_move_to(void *c, float pos)
{
    sc_set_position(c, pos);
    return true;
}
static void    st_quick_stop(void *c) { sc_quick_stop(c); }
static void    st_clear_fault(void *c) { sc_clear_faults(c); }
static bool    st_is_enabled(void *c) { return ((sc_t *)c)->enabled; }
static bool    st_is_moving(void *c) { return sc_is_moving(c); }
static float   st_position(void *c) { return sc_get_position(c); }
static float   st_current(void *c) { return ((sc_t *)c)->enabled ? ((sc_t *)c)->cfg.i_run : 0.0f; }
static uint8_t st_fault(void *c) { return (uint8_t)(((sc_t *)c)->fault & 0xFFu); }

#define CFG(f) ((uint16_t)offsetof(sc_config_t, f))

static const ap_float_t ST_PAR[] = {
    {CP_PAR_VEL_MAX, AP_ANGLE, CFG(vel_max), 0.0f, 1, 36000000},
    {CP_PAR_ACC_MAX, AP_ANGLE, CFG(acc_max), 0.0f, 1, INT32_MAX},
    {CP_PAR_ACC_STOP, AP_ANGLE, CFG(acc_stop), 0.0f, 1, INT32_MAX},
    {CP_PAR_POS_MIN, AP_ANGLE, CFG(pos_min), 0.0f, -INT32_MAX, INT32_MAX},
    {CP_PAR_POS_MAX, AP_ANGLE, CFG(pos_max), 0.0f, -INT32_MAX, INT32_MAX},
    {CP_PAR_FOLLOW_ERR, AP_ANGLE, CFG(following_err_max), 0.0f, 1, 36000},
    {CP_PAR_CORR_MAX, AP_ANGLE, CFG(corr_max), 0.0f, 1, 36000},
    /* real cihazda port bunu sürücüyə (TMC2209 IRUN) yazır */
    {CP_PAR_I_MAX, AP_OFF, CFG(i_run), 1e-3f, 1, 5000},
    {CP_PAR_GEAR, AP_OFF | AP_REINIT, CFG(gear_ratio), 1e-3f, 100, 100000000},
    {CP_PAR_BW_CORR, AP_OFF | AP_REINIT, CFG(bw_corr_hz), 1e-3f, 0, 50000},
};
#define N_ST_PAR (sizeof ST_PAR / sizeof ST_PAR[0])

static bool st_get_param(void *c, uint8_t id, int32_t *v)
{
    const sc_t        *s   = c;
    const sc_config_t *cfg = &s->cfg;
    const ap_float_t  *p   = ap_find(ST_PAR, N_ST_PAR, id);
    if (p != NULL) {
        *v = ap_get(p, cfg);
        return true;
    }
    switch (id) {
    case CP_PAR_BACKLASH:   *v = cp_rad_to_cdeg(s->bl.b_est); return true;
    case CP_PAR_BL_LEARN:   *v = ap_round(cfg->bl_learn * 1000.0f); return true;
    case CP_PAR_OUT_ZERO:   *v = cfg->out_zero; return true;
    case CP_PAR_OUT_RAW:    *v = (s->o_init && s->out_valid) ? (int32_t)s->o_last_raw : -1; return true;
    case CP_PAR_MOTOR_DIR:  *v = cfg->dir; return true;
    case CP_PAR_OUT_DIR:    *v = cfg->out_dir; return true;
    case CP_PAR_FEEDBACK:   *v = (int32_t)cfg->feedback; return true;
    case CP_PAR_MOTOR_CPR:  *v = cfg->steps_per_rev; return true;
    case CP_PAR_MICROSTEPS: *v = cfg->microsteps; return true;
    default:                return false;
    }
}

static bool st_set_param(void *c, uint8_t id, int32_t v)
{
    sc_t             *s = c;
    const ap_float_t *p = ap_find(ST_PAR, N_ST_PAR, id);

    if (p != NULL) {
        if ((p->flags & AP_OFF) != 0u && s->enabled) {
            return false;
        }
        sc_config_t tmp = s->cfg;
        if (!ap_put(p, &tmp, v) || !(tmp.pos_min < tmp.pos_max)) {
            return false;
        }
        s->cfg = tmp;
        if ((p->flags & AP_REINIT) != 0u) {
            (void)sc_reconfigure(s);
        }
        return true;
    }

    if (s->enabled) {
        return false; /* aşağıdakılar işləyərkən addım hədəfini sıçradardı */
    }
    sc_config_t *cfg = &s->cfg;
    switch (id) {
    case CP_PAR_BACKLASH:
    case CP_PAR_BL_LEARN:
        if (v < 0 || v > 1000) {
            return false;
        }
        if (id == CP_PAR_BACKLASH) {
            cfg->backlash = cp_cdeg_to_rad(v);
        } else {
            cfg->bl_learn = (float)v / 1000.0f;
        }
        sc_backlash_setup(s);
        return true;
    case CP_PAR_OUT_ZERO:
        if (v == -1) {
            if (!s->o_init || !s->out_valid) {
                return false;
            }
            v = (int32_t)s->o_last_raw;
        }
        if (v < 0 || v >= cfg->out_cpr) {
            return false;
        }
        cfg->out_zero = v;
        s->o_init     = false;
        return true;
    case CP_PAR_MOTOR_DIR:
    case CP_PAR_OUT_DIR:
        if (v != 1 && v != -1) {
            return false;
        }
        if (id == CP_PAR_MOTOR_DIR) {
            cfg->dir = (int8_t)v;
        } else {
            cfg->out_dir = (int8_t)v;
            s->o_init    = false;
        }
        return true;
    case CP_PAR_FEEDBACK:
        if (v != (int32_t)SC_FB_OPEN && v != (int32_t)SC_FB_DUAL) {
            return false;
        }
        cfg->feedback = (sc_feedback_t)v;
        return true;
    case CP_PAR_MOTOR_CPR:
        if (v < 1 || v > 100000) {
            return false;
        }
        cfg->steps_per_rev = v;
        (void)sc_reconfigure(s);
        return true;
    case CP_PAR_MICROSTEPS:
        if (v < 1 || v > 256 || (v & (v - 1)) != 0) {
            return false; /* 2-nin qüvvəti */
        }
        cfg->microsteps = v;
        (void)sc_reconfigure(s);
        return true;
    default:
        return false;
    }
}

void axis_stepper_bind(cn_axis_t *ax, sc_t *s)
{
    ax->dev_type    = CP_DEV_STEPPER;
    ax->ctx         = s;
    ax->enable      = st_enable;
    ax->disable     = st_disable;
    ax->stream      = st_stream;
    ax->move_to     = st_move_to;
    ax->quick_stop  = st_quick_stop;
    ax->clear_fault = st_clear_fault;
    ax->is_enabled  = st_is_enabled;
    ax->is_moving   = st_is_moving;
    ax->position    = st_position;
    ax->current     = st_current;
    ax->fault       = st_fault;
    ax->set_param   = st_set_param;
    ax->get_param   = st_get_param;
    ax->ident_start = NULL; /* identifikasiya yoxdur */
}
