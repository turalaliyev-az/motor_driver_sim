#include "axis_dc.h"

#include <math.h>
#include <stddef.h>

#include "axis_param.h"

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
static bool    dc_ident_start(void *c)
{
    mc_t *m = c;
    return mc_ident_start(m, &m->id.cfg); /* ID_VOLT / ID_TRAVEL m->id.cfg-də saxlanılır */
}

/* protokolun kodları mc_ident.h ilə eynidir (müxtəlif enum-lar: int kimi müqayisə) */
#define SAME(a, b) ((int)(a) == (int)(b))
_Static_assert(SAME(CP_ID_DONE, MCI_DONE) && SAME(CP_ID_FAILED, MCI_FAILED) && SAME(CP_ID_RUNNING, MCI_RUNNING),
               "ID_STATE");
_Static_assert(SAME(CP_IDE_MOVED, MCI_E_MOVED) && SAME(CP_IDE_STATE, MCI_E_STATE) && SAME(CP_IDE_L, MCI_E_L) &&
                   SAME(CP_IDE_FIT, MCI_E_FIT) && SAME(CP_IDE_ISENSE, MCI_E_ISENSE) &&
                   SAME(CP_IDE_STEADY, MCI_E_STEADY) && SAME(CP_IDE_NOMOTION, MCI_E_NOMOTION) &&
                   SAME(CP_IDE_CURRENT, MCI_E_CURRENT) && SAME(CP_IDE_ABORT, MCI_E_ABORT),
               "ID_STATE xəta kodları");
#undef SAME

/* identifikasiyanın nəticələri (son icra) */
static bool dc_get_ident(const mc_t *m, uint8_t id, int32_t *v)
{
    const mci_t        *d = &m->id;
    const mci_result_t *r = &d->res;
    switch (id) {
    case CP_PAR_ID_STATE:
        *v = (int32_t)((uint32_t)d->state | ((uint32_t)d->err << 8) | ((uint32_t)d->progress << 16));
        return true;
    case CP_PAR_ID_VOLT:      *v = ap_round(d->cfg.v_max * 1000.0f); return true;
    case CP_PAR_ID_TRAVEL:    *v = cp_rad_to_cdeg(d->cfg.travel > 0.0f ? d->cfg.travel : MCI_TRAVEL_DEFAULT); return true;
    case CP_PAR_ID_R:         *v = ap_round(r->R * 1e3f); return true;
    case CP_PAR_ID_L:         *v = ap_round(r->L * 1e6f); return true;
    case CP_PAR_ID_KT:        *v = ap_round(r->Kt * 1e6f); return true;
    case CP_PAR_ID_J:         *v = ap_round(r->J * 1e9f); return true;
    case CP_PAR_ID_TC:        *v = ap_round(r->Tc * 1e6f); return true;
    case CP_PAR_ID_B:         *v = ap_round(r->b * 1e9f); return true;
    case CP_PAR_ID_TG:        *v = ap_round(r->Tg * 1e6f); return true;
    case CP_PAR_ID_GEAR:      *v = ap_round(r->gear * 1e3f); return true;
    case CP_PAR_ID_BACKLASH:  *v = (r->backlash < 0.0f) ? -1 : cp_rad_to_cdeg(r->backlash); return true;
    case CP_PAR_ID_MOTOR_DIR: *v = r->motor_dir; return true;
    case CP_PAR_ID_OUT_DIR:   *v = r->out_dir; return true;
    case CP_PAR_ID_VD:        *v = ap_round(r->Vd * 1e3f); return true;
    case CP_PAR_ID_IOFF:      *v = ap_round(r->i_offset * 1e3f); return true;
    case CP_PAR_ID_FIT:       *v = ap_round(r->fit_rms * 1e3f); return true;
    default:                  return false;
    }
}

#define CFG(f) ((uint16_t)offsetof(mc_config_t, f))

/* float parametrlər: id, bayraqlar, sahə, vahid, diapazon (protokol vahidində) */
static const ap_float_t DC_PAR[] = {
    {CP_PAR_VEL_MAX, AP_ANGLE, CFG(vel_max), 0.0f, 1, 36000000},
    {CP_PAR_ACC_MAX, AP_ANGLE, CFG(acc_max), 0.0f, 1, INT32_MAX},
    {CP_PAR_ACC_STOP, AP_ANGLE, CFG(acc_stop), 0.0f, 1, INT32_MAX},
    {CP_PAR_POS_MIN, AP_ANGLE, CFG(pos_min), 0.0f, -INT32_MAX, INT32_MAX},
    {CP_PAR_POS_MAX, AP_ANGLE, CFG(pos_max), 0.0f, -INT32_MAX, INT32_MAX},
    {CP_PAR_FOLLOW_ERR, AP_ANGLE, CFG(following_err_max), 0.0f, 1, 36000},
    {CP_PAR_CORR_MAX, AP_ANGLE, CFG(corr_max), 0.0f, 1, 36000},
    {CP_PAR_I_MAX, 0u, CFG(i_max), 1e-3f, 1, 100000},
    {CP_PAR_I_TRIP, 0u, CFG(i_trip), 1e-3f, 1, 200000},
    {CP_PAR_VBUS_MIN, 0u, CFG(vbus_min), 1e-3f, 1000, 200000},
    {CP_PAR_VBUS_MAX, 0u, CFG(vbus_max), 1e-3f, 0, 200000},
    {CP_PAR_DUTY_MAX, 0u, CFG(duty_max), 1e-3f, 100, 990},
    {CP_PAR_GEAR, AP_OFF | AP_REINIT, CFG(gear_ratio), 1e-3f, 100, 100000000},
    {CP_PAR_R, AP_OFF | AP_REINIT, CFG(R), 1e-3f, 1, 1000000},
    {CP_PAR_L, AP_OFF | AP_REINIT, CFG(L), 1e-6f, 1, 1000000},
    {CP_PAR_KT, AP_OFF | AP_REINIT, CFG(Kt), 1e-6f, 100, 10000000},
    {CP_PAR_J_MOTOR, AP_OFF | AP_REINIT, CFG(J_motor), 1e-9f, 1, INT32_MAX},
    {CP_PAR_J_LOAD, AP_OFF | AP_REINIT, CFG(J_load), 1e-9f, 0, INT32_MAX},
    {CP_PAR_BW_CUR, AP_OFF | AP_REINIT, CFG(bw_current_hz), 1e-3f, 10000, 2000000},
    {CP_PAR_BW_VEL, AP_OFF | AP_REINIT, CFG(bw_velocity_hz), 1e-3f, 100, 1000000},
    {CP_PAR_BW_POS, AP_OFF | AP_REINIT, CFG(bw_position_hz), 1e-3f, 100, 100000},
    {CP_PAR_BW_CORR, AP_OFF | AP_REINIT, CFG(bw_corr_hz), 1e-3f, 0, 50000},
    {CP_PAR_BW_OBS, AP_OFF | AP_REINIT, CFG(bw_observer_hz), 1e-3f, 1000, 5000000},
};
#define N_DC_PAR (sizeof DC_PAR / sizeof DC_PAR[0])

/* cfg-nin daxili ardıcıllığı: yazmadan əvvəl surətdə yoxlanılır */
static bool dc_cfg_ok(const mc_config_t *c)
{
    return c->i_max <= c->i_trip && c->pos_min < c->pos_max &&
           (c->vbus_max <= 0.0f || c->vbus_max > c->vbus_min);
}

static bool dc_get_param(void *c, uint8_t id, int32_t *v)
{
    const mc_t        *m   = c;
    const mc_config_t *cfg = &m->cfg;
    const ap_float_t  *p   = ap_find(DC_PAR, N_DC_PAR, id);
    if (p != NULL) {
        *v = ap_get(p, cfg);
        return true;
    }
    switch (id) {
    case CP_PAR_BACKLASH:  *v = cp_rad_to_cdeg(m->bl.b_est); return true;
    case CP_PAR_BL_LEARN:  *v = ap_round(cfg->bl_learn * 1000.0f); return true;
    case CP_PAR_BL_FRIC: /* kompensasiya söndürülübsə mənası yoxdur (və saxlanmır) */
        if (m->bl.b0 <= 0.0f) {
            return false;
        }
        *v = ap_round(m->bl.fric * 1000.0f);
        return true;
    case CP_PAR_BL_KEEP:
        if (m->bl.b0 <= 0.0f) {
            return false;
        }
        *v = ap_round(m->bl.keep_thr * 1000.0f);
        return true;
    case CP_PAR_OUT_ZERO:  *v = cfg->out_zero; return true;
    case CP_PAR_OUT_RAW:   *v = (m->o_init && m->out_valid) ? (int32_t)m->o_last_raw : -1; return true;
    case CP_PAR_MOTOR_DIR: *v = cfg->motor_dir; return true;
    case CP_PAR_OUT_DIR:   *v = cfg->out_dir; return true;
    case CP_PAR_FEEDBACK:  *v = (int32_t)cfg->feedback; return true;
    case CP_PAR_MOTOR_CPR: *v = cfg->motor_cpr; return true;
    default:               return dc_get_ident(m, id, v);
    }
}

static bool dc_set_param(void *c, uint8_t id, int32_t v)
{
    mc_t             *m        = c;
    const bool        disabled = (m->mode == MC_MODE_DISABLED);
    const ap_float_t *p        = ap_find(DC_PAR, N_DC_PAR, id);

    if (p != NULL) {
        if ((p->flags & AP_OFF) != 0u && !disabled) {
            return false; /* işləyərkən dəyişmək gainləri/vahidləri sıçradardı */
        }
        mc_config_t tmp = m->cfg;
        if (!ap_put(p, &tmp, v) || !dc_cfg_ok(&tmp)) {
            return false;
        }
        m->cfg = tmp;
        if ((p->flags & AP_REINIT) != 0u) {
            (void)mc_reconfigure(m);
        }
        return true;
    }

    if (!disabled) {
        return false; /* aşağıdakıların hamısı yalnız söndürülmüş halda */
    }
    mc_config_t *cfg = &m->cfg;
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
        mc_backlash_setup(m);
        return true;
    case CP_PAR_BL_FRIC: /* öyrənilmiş f̂: saxlanmış qiymət "yığılmış" sayılır (n_fric = 2) */
        if (v < 0 || (float)v > cfg->i_max * 1000.0f || m->bl.b0 <= 0.0f) {
            return false;
        }
        m->bl.fric   = (float)v / 1000.0f;
        m->bl.n_fric = (v > 0) ? 2u : 0u;
        return true;
    case CP_PAR_BL_KEEP:
        if (v < 0 || (float)v > cfg->i_trip * 1000.0f || m->bl.b0 <= 0.0f) {
            return false;
        }
        m->bl.keep_thr = (float)v / 1000.0f;
        return true;
    case CP_PAR_OUT_ZERO:
        if (v == -1) {
            if (!m->o_init || !m->out_valid) {
                return false; /* encoder oxunmur */
            }
            v = (int32_t)m->o_last_raw;
        }
        if (v < 0 || v >= cfg->out_cpr) {
            return false;
        }
        cfg->out_zero = v;
        m->o_init     = false; /* növbəti oxunuş yeni sıfıra görə yerləşdirilir */
        return true;
    case CP_PAR_MOTOR_DIR:
    case CP_PAR_OUT_DIR:
        if (v != 1 && v != -1) {
            return false;
        }
        if (id == CP_PAR_MOTOR_DIR) {
            cfg->motor_dir = (int8_t)v;
        } else {
            cfg->out_dir = (int8_t)v;
            m->o_init    = false;
        }
        return true;
    case CP_PAR_FEEDBACK:
        if (v < (int32_t)MC_FB_MOTOR || v > (int32_t)MC_FB_DUAL) {
            return false;
        }
        cfg->feedback = (mc_feedback_t)v;
        return true;
    case CP_PAR_MOTOR_CPR:
        if (v < 4 || v > (1 << 24)) {
            return false;
        }
        cfg->motor_cpr = v;
        (void)mc_reconfigure(m);
        return true;
    case CP_PAR_ID_VOLT: /* identifikasiya gedərkən rədd edilir (yuxarıda: oynaq söndürülməyib) */
        if (v < 0 || v > 60000) {
            return false;
        }
        m->id.cfg.v_max = (float)v * 1e-3f;
        return true;
    case CP_PAR_ID_TRAVEL:
        if (v < 100 || v > 18000) {
            return false;
        }
        m->id.cfg.travel = cp_cdeg_to_rad(v);
        return true;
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
    ax->ident_start = dc_ident_start;
}
