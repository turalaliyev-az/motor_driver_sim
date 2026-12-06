#include "axis_stepper.h"

#include <math.h>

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

static bool st_get_param(void *c, uint8_t id, int32_t *v)
{
    const sc_config_t *cfg = &((sc_t *)c)->cfg;
    switch (id) {
    case CP_PAR_VEL_MAX: *v = cp_rad_to_cdeg(cfg->vel_max); return true;
    case CP_PAR_ACC_MAX: *v = cp_rad_to_cdeg(cfg->acc_max); return true;
    case CP_PAR_I_MAX:   *v = (int32_t)lroundf(cfg->i_run * 1000.0f); return true;
    case CP_PAR_POS_MIN: *v = cp_rad_to_cdeg(cfg->pos_min); return true;
    case CP_PAR_POS_MAX: *v = cp_rad_to_cdeg(cfg->pos_max); return true;
    case CP_PAR_BACKLASH: *v = cp_rad_to_cdeg(((sc_t *)c)->bl.b_est); return true;
    case CP_PAR_BL_LEARN: *v = (int32_t)lroundf(cfg->bl_learn * 1000.0f); return true;
    default:             return false;
    }
}

static bool st_set_param(void *c, uint8_t id, int32_t v)
{
    sc_config_t *cfg = &((sc_t *)c)->cfg;
    switch (id) {
    case CP_PAR_VEL_MAX:
        if (v <= 0) {
            return false;
        }
        cfg->vel_max = cp_cdeg_to_rad(v);
        return true;
    case CP_PAR_ACC_MAX:
        if (v <= 0) {
            return false;
        }
        cfg->acc_max = cp_cdeg_to_rad(v);
        return true;
    case CP_PAR_I_MAX: /* real cihazda: sürücüyə (TMC UART/SPI) yazılmalıdır */
        if (v <= 0 || v > 5000) {
            return false;
        }
        cfg->i_run = (float)v / 1000.0f;
        return true;
    case CP_PAR_POS_MIN:
        if (cp_cdeg_to_rad(v) >= cfg->pos_max) {
            return false;
        }
        cfg->pos_min = cp_cdeg_to_rad(v);
        return true;
    case CP_PAR_POS_MAX:
        if (cp_cdeg_to_rad(v) <= cfg->pos_min) {
            return false;
        }
        cfg->pos_max = cp_cdeg_to_rad(v);
        return true;
    case CP_PAR_BACKLASH:
    case CP_PAR_BL_LEARN: {
        sc_t *st = c;
        if (st->enabled || v < 0 || v > 1000) {
            return false; /* işləyərkən dəyişmək addım hədəfini sıçradardı */
        }
        if (id == CP_PAR_BACKLASH) {
            cfg->backlash = cp_cdeg_to_rad(v);
        } else {
            cfg->bl_learn = (float)v / 1000.0f;
        }
        sc_backlash_setup(st);
        return true;
    }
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
}
