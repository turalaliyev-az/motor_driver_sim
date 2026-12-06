#include "axis_dc.h"

#include <math.h>

static bool dc_enable(void *c)
{
    mc_t *m = c;
    mc_enable(m, MC_MODE_POSITION);
    return m->mode == MC_MODE_POSITION;
}
static void dc_disable(void *c) { mc_disable(c); }
static void dc_stream(void *c, float pos, float vel) { mc_set_stream(c, pos, vel); }
static bool dc_move_to(void *c, float pos)
{
    mc_set_position(c, pos);
    return true;
}
static void dc_quick_stop(void *c) { mc_quick_stop(c); }
static void dc_clear_fault(void *c) { mc_clear_faults(c); }
static bool dc_is_enabled(void *c) { return ((mc_t *)c)->mode != MC_MODE_DISABLED; }
static bool dc_is_moving(void *c)
{
    const mc_t *m = c;
    return m->mode == MC_MODE_POSITION && !m->streaming &&
           (m->sp_vel != 0.0f || m->sp_pos != m->target);
}
static float   dc_position(void *c) { return mc_get_position(c); }
static float   dc_current(void *c) { return ((mc_t *)c)->i_meas; }
static uint8_t dc_fault(void *c) { return (uint8_t)(((mc_t *)c)->fault & 0xFFu); }

static bool dc_get_param(void *c, uint8_t id, int32_t *v)
{
    const mc_config_t *cfg = &((mc_t *)c)->cfg;
    switch (id) {
    case CP_PAR_VEL_MAX: *v = cp_rad_to_cdeg(cfg->vel_max); return true;
    case CP_PAR_ACC_MAX: *v = cp_rad_to_cdeg(cfg->acc_max); return true;
    case CP_PAR_I_MAX:   *v = (int32_t)lroundf(cfg->i_max * 1000.0f); return true;
    case CP_PAR_POS_MIN: *v = cp_rad_to_cdeg(cfg->pos_min); return true;
    case CP_PAR_POS_MAX: *v = cp_rad_to_cdeg(cfg->pos_max); return true;
    case CP_PAR_BACKLASH: *v = cp_rad_to_cdeg(((mc_t *)c)->bl.b_est); return true;
    case CP_PAR_BL_LEARN: *v = (int32_t)lroundf(cfg->bl_learn * 1000.0f); return true;
    default:             return false;
    }
}

static bool dc_set_param(void *c, uint8_t id, int32_t v)
{
    mc_config_t *cfg = &((mc_t *)c)->cfg;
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
    case CP_PAR_I_MAX:
        if (v <= 0 || (float)v > cfg->i_trip * 1000.0f) {
            return false;
        }
        cfg->i_max = (float)v / 1000.0f;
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
        mc_t *m = c;
        if (m->mode != MC_MODE_DISABLED || v < 0 || (id == CP_PAR_BL_LEARN && v > 1000) ||
            (id == CP_PAR_BACKLASH && v > 1000)) {
            return false; /* işləyərkən dəyişmək motor hədəfini sıçradardı */
        }
        if (id == CP_PAR_BACKLASH) {
            cfg->backlash = cp_cdeg_to_rad(v);
        } else {
            cfg->bl_learn = (float)v / 1000.0f;
        }
        mc_backlash_setup(m);
        return true;
    }
    default:
        return false;
    }
}

void axis_dc_bind(cn_axis_t *ax, mc_t *m)
{
    ax->dev_type    = CP_DEV_DC;
    ax->ctx         = m;
    ax->enable      = dc_enable;
    ax->disable     = dc_disable;
    ax->stream      = dc_stream;
    ax->move_to     = dc_move_to;
    ax->quick_stop  = dc_quick_stop;
    ax->clear_fault = dc_clear_fault;
    ax->is_enabled  = dc_is_enabled;
    ax->is_moving   = dc_is_moving;
    ax->position    = dc_position;
    ax->current     = dc_current;
    ax->fault       = dc_fault;
    ax->set_param   = dc_set_param;
    ax->get_param   = dc_get_param;
}
