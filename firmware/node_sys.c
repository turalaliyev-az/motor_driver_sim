#include "node_sys.h"

#include <math.h>
#include <string.h>

#include "axis_param.h"

const uint8_t NSYS_PERSIST_DC[] = {
    /* motor modeli (nüvəni yenidən qurur, ona görə əvvəl) */
    CP_PAR_GEAR, CP_PAR_MOTOR_CPR, CP_PAR_R, CP_PAR_L, CP_PAR_KT, CP_PAR_J_MOTOR, CP_PAR_J_LOAD,
    CP_PAR_BW_CUR, CP_PAR_BW_VEL, CP_PAR_BW_POS, CP_PAR_BW_CORR, CP_PAR_BW_OBS,
    /* encoderlər */
    CP_PAR_FEEDBACK, CP_PAR_MOTOR_DIR, CP_PAR_OUT_DIR, CP_PAR_OUT_ZERO,
    /* limitlər */
    CP_PAR_I_TRIP, CP_PAR_I_MAX, CP_PAR_DUTY_MAX, CP_PAR_VBUS_MIN, CP_PAR_VBUS_MAX, CP_PAR_VEL_MAX,
    CP_PAR_ACC_MAX, CP_PAR_ACC_STOP, CP_PAR_POS_MIN, CP_PAR_POS_MAX, CP_PAR_FOLLOW_ERR, CP_PAR_CORR_MAX,
    /* boşluq: BACKLASH kompensatoru sıfırlayır, öyrənilmişlər ondan sonra */
    CP_PAR_BACKLASH, CP_PAR_BL_LEARN, CP_PAR_BL_FRIC, CP_PAR_BL_KEEP,
    /* platforma */
    CP_PAR_NODE_ID, CP_PAR_TEMP_MAX, CP_PAR_BRAKE_REL, CP_PAR_BRAKE_ENG,
};
const size_t NSYS_N_PERSIST_DC = sizeof NSYS_PERSIST_DC;

const uint8_t NSYS_PERSIST_STEP[] = {
    CP_PAR_GEAR, CP_PAR_MOTOR_CPR, CP_PAR_MICROSTEPS, CP_PAR_BW_CORR,
    CP_PAR_FEEDBACK, CP_PAR_MOTOR_DIR, CP_PAR_OUT_DIR, CP_PAR_OUT_ZERO,
    CP_PAR_I_MAX, CP_PAR_VEL_MAX, CP_PAR_ACC_MAX, CP_PAR_ACC_STOP, CP_PAR_POS_MIN, CP_PAR_POS_MAX,
    CP_PAR_FOLLOW_ERR, CP_PAR_CORR_MAX,
    CP_PAR_BACKLASH, CP_PAR_BL_LEARN,
    CP_PAR_NODE_ID, CP_PAR_TEMP_MAX, CP_PAR_BRAKE_REL, CP_PAR_BRAKE_ENG,
};
const size_t NSYS_N_PERSIST_STEP = sizeof NSYS_PERSIST_STEP;

/* ------------------------------------------------------------------------- */

static bool inner_on(const nsys_t *s)
{
    return s->inner->is_enabled(s->inner->ctx);
}

static uint8_t inner_fault(const nsys_t *s)
{
    return s->inner->fault(s->inner->ctx);
}

static void go_off(nsys_t *s)
{
    s->st            = NS_OFF;
    s->timer         = 0u;
    s->brake_release = false;
    if (inner_on(s)) {
        s->inner->disable(s->inner->ctx);
    }
}

/* ---- can_node-un gördüyü oynaq ---- */

static bool identing(const nsys_t *s)
{
    return s->st == NS_ID_PREP || s->st == NS_IDENT;
}

static bool o_enable(void *c)
{
    nsys_t *s = c;
    if (inner_fault(s) != 0u || !s->meas.hw_ready || s->save_state != NS_SAVE_IDLE || s->reboot_req ||
        identing(s)) {
        return false;
    }
    switch (s->st) {
    case NS_ON:
    case NS_ENABLING:
        return true;
    case NS_DISABLING: /* motor hələ saxlayır: tormozu yenidən aç */
        break;
    case NS_OFF:
    default:
        if (!s->inner->enable(s->inner->ctx)) {
            return false;
        }
        break;
    }
    s->brake_release = true;
    if (s->cfg.has_brake && s->cfg.brake_release_ms > 0u) {
        s->st    = NS_ENABLING;
        s->timer = s->cfg.brake_release_ms;
    } else {
        s->st    = NS_ON;
        s->timer = 0u;
    }
    return true;
}

static void o_disable(void *c)
{
    nsys_t *s = c;
    if (s->st == NS_DISABLING) {
        return;
    }
    if (identing(s)) {
        go_off(s); /* identifikasiyanı dayandır (nüvə: MCI_E_ABORT), tormozu bağla */
        return;
    }
    if ((s->st == NS_ON || s->st == NS_ENABLING) && inner_on(s) && s->cfg.has_brake &&
        s->cfg.brake_engage_ms > 0u) {
        /* motor yükü saxlayır, tormoz bağlanır, sonra söndürülür */
        s->brake_release = false;
        s->inner->quick_stop(s->inner->ctx);
        s->st    = NS_DISABLING;
        s->timer = s->cfg.brake_engage_ms;
        return;
    }
    go_off(s);
}

static void o_stream(void *c, float p, float v)
{
    nsys_t *s = c;
    if (s->st == NS_ON) {
        s->inner->stream(s->inner->ctx, p, v);
    }
}

static bool o_move_to(void *c, float p)
{
    nsys_t *s = c;
    return s->st == NS_ON && s->inner->move_to(s->inner->ctx, p);
}

static void o_quick_stop(void *c)
{
    nsys_t *s = c;
    if (identing(s)) {
        go_off(s);
    } else if (inner_on(s)) {
        s->inner->quick_stop(s->inner->ctx);
    }
}

static void o_clear_fault(void *c)
{
    nsys_t *s = c;
    if (s->port.clear_hw != NULL) {
        s->port.clear_hw(s->port.user);
    }
    s->uv_cnt = 0u;
    s->ov_cnt = 0u;
    s->inner->clear_fault(s->inner->ctx); /* şərt davam edirsə növbəti tikdə yenidən qoyulur */
}

static bool    o_is_enabled(void *c) { return ((nsys_t *)c)->st == NS_ON; }
static bool    o_is_moving(void *c) { return ((nsys_t *)c)->inner->is_moving(((nsys_t *)c)->inner->ctx); }
static float   o_position(void *c) { return ((nsys_t *)c)->inner->position(((nsys_t *)c)->inner->ctx); }
static float   o_current(void *c) { return ((nsys_t *)c)->inner->current(((nsys_t *)c)->inner->ctx); }
static uint8_t o_fault(void *c) { return inner_fault(c); }

static uint32_t sys_flags(const nsys_t *s)
{
    uint32_t f = s->sys_flags;
    if (!s->meas.hw_ready) {
        f |= CP_SYS_NOT_READY;
    }
    if (s->save_state != NS_SAVE_IDLE) {
        f |= CP_SYS_SAVE_BUSY;
    }
    if (s->meas.temp_present && !s->meas.temp_ok) {
        f |= CP_SYS_TEMP_SENSOR;
    }
    return f;
}

static bool o_get_param(void *c, uint8_t id, int32_t *v)
{
    const nsys_t *s = c;
    switch (id) {
    case CP_PAR_NODE_ID:     *v = s->node_id_cfg; return true;
    case CP_PAR_VBUS:        *v = ap_round(s->meas.vbus * 1000.0f); return true;
    case CP_PAR_TEMP:
        *v = (s->meas.temp_present && s->meas.temp_ok) ? ap_round(s->meas.temp_c * 10.0f) : INT32_MIN;
        return true;
    case CP_PAR_TEMP_MAX:    *v = ap_round(s->cfg.temp_max * 10.0f); return true;
    case CP_PAR_RESET_CAUSE: *v = (int32_t)s->reset_cause; return true;
    case CP_PAR_CRASH_PC:    *v = (int32_t)s->crash_pc; return true;
    case CP_PAR_SYS_FLAGS:   *v = (int32_t)sys_flags(s); return true;
    case CP_PAR_FW_VERSION:  *v = (int32_t)s->cfg.fw_version; return true;
    case CP_PAR_UPTIME:      *v = (int32_t)(s->ms / 1000u); return true;
    case CP_PAR_BRAKE_REL:
    case CP_PAR_BRAKE_ENG:
        if (!s->cfg.has_brake) {
            return false;
        }
        *v = (id == CP_PAR_BRAKE_REL) ? s->cfg.brake_release_ms : s->cfg.brake_engage_ms;
        return true;
    case CP_PAR_ID_STATE:
        if (s->st == NS_ID_PREP) { /* tormoz açılır: nüvədə hələ əvvəlki icranın vəziyyəti var */
            *v = CP_ID_RUNNING;
            return true;
        }
        return s->inner->get_param(s->inner->ctx, id, v);
    default:
        if (s->port.read_param != NULL && s->port.read_param(s->port.user, id, v)) {
            return true;
        }
        return s->inner->get_param(s->inner->ctx, id, v);
    }
}

static bool o_set_param(void *c, uint8_t id, int32_t v)
{
    nsys_t *s = c;
    int32_t dummy;
    switch (id) {
    case CP_PAR_NODE_ID:
        if (v < (int32_t)CP_NODE_MIN || v > (int32_t)CP_NODE_MAX) {
            return false;
        }
        s->node_id_cfg = (uint8_t)v;
        return true;
    case CP_PAR_TEMP_MAX:
        if (v < 200 || v > 1500) {
            return false;
        }
        s->cfg.temp_max = (float)v * 0.1f;
        return true;
    case CP_PAR_BRAKE_REL:
    case CP_PAR_BRAKE_ENG:
        if (!s->cfg.has_brake || s->st != NS_OFF || v < 0 || v > 2000) {
            return false;
        }
        if (id == CP_PAR_BRAKE_REL) {
            s->cfg.brake_release_ms = (uint16_t)v;
        } else {
            s->cfg.brake_engage_ms = (uint16_t)v;
        }
        return true;
    case CP_PAR_VBUS:
    case CP_PAR_TEMP:
    case CP_PAR_RESET_CAUSE:
    case CP_PAR_CRASH_PC:
    case CP_PAR_SYS_FLAGS:
    case CP_PAR_FW_VERSION:
    case CP_PAR_UPTIME:
        return false; /* yalnız oxu */
    default:
        if (s->port.read_param != NULL && s->port.read_param(s->port.user, id, &dummy)) {
            return false; /* portun statistikası: yalnız oxu */
        }
        return s->inner->set_param(s->inner->ctx, id, v);
    }
}

/* ---- komandalar ---- */

uint32_t nsys_snapshot(nsys_t *s, uint32_t *dst, uint32_t max_words)
{
    if (max_words < 3u) {
        return 0u;
    }
    uint32_t n = 0u;
    for (size_t k = 0u; k < s->cfg.n_persist && 3u + 2u * (n + 1u) <= max_words; k++) {
        int32_t v;
        if (o_get_param(s, s->cfg.persist[k], &v)) {
            dst[3u + 2u * n]      = s->cfg.persist[k];
            dst[3u + 2u * n + 1u] = (uint32_t)v;
            n++;
        }
    }
    dst[0] = NSYS_FMT_MAGIC;
    dst[1] = s->cfg.dev_type;
    dst[2] = n;
    return 3u + 2u * n;
}

static uint8_t on_cmd(void *c, uint8_t op)
{
    nsys_t *s = c;
    switch (op) {
    case CP_CMD_SAVE:
    case CP_CMD_RESET_PARAMS:
        if (s->save_state != NS_SAVE_IDLE) {
            /* master təkrar göndərib: gözləyən əməliyyat bitəndə bir ACK gedəcək */
            return (s->save_op == op) ? (uint8_t)CN_ACK_DEFERRED : (uint8_t)CP_ERR_STATE;
        }
        if (s->st != NS_OFF || inner_on(s) || s->reboot_req) {
            return CP_ERR_STATE;
        }
        if (op == CP_CMD_SAVE) {
            s->payload_n = nsys_snapshot(s, s->payload, NSYS_PAYLOAD_W);
        } else {
            s->payload[0] = NSYS_FMT_MAGIC;
            s->payload[1] = s->cfg.dev_type;
            s->payload[2] = 0u;
            s->payload_n  = 3u;
        }
        if (s->have_saved && s->payload_n == s->saved_n &&
            ps_crc32(0u, s->payload, 4u * s->payload_n) == s->saved_crc) {
            return CP_OK; /* flash-dakı ilə eynidir: yazmağa ehtiyac yoxdur */
        }
        s->save_op    = op;
        s->save_state = NS_SAVE_REQ;
        return CN_ACK_DEFERRED;
    case CP_CMD_IDENT:
        if (s->inner->ident_start == NULL) {
            return CP_ERR_UNSUPPORTED;
        }
        if (inner_fault(s) != 0u) {
            return CP_ERR_FAULT;
        }
        if (s->st != NS_OFF || inner_on(s) || s->save_state != NS_SAVE_IDLE || s->reboot_req ||
            !s->meas.hw_ready) {
            return CP_ERR_STATE;
        }
        s->brake_release = true;
        if (s->cfg.has_brake && s->cfg.brake_release_ms > 0u) {
            s->st    = NS_ID_PREP; /* nüvə tormoz açılandan sonra başlayır (tick) */
            s->timer = s->cfg.brake_release_ms;
            return CP_OK;
        }
        if (!s->inner->ident_start(s->inner->ctx)) {
            s->brake_release = false;
            return CP_ERR_STATE;
        }
        s->st = NS_IDENT;
        return CP_OK;
    case CP_CMD_REBOOT:
        if (s->st != NS_OFF || inner_on(s) || s->save_state != NS_SAVE_IDLE) {
            return CP_ERR_STATE;
        }
        s->reboot_at  = s->ms + NSYS_REBOOT_MS;
        s->reboot_req = true;
        return CP_OK;
    default:
        return CP_ERR_UNSUPPORTED;
    }
}

/* ------------------------------------------------------------------------- */

void nsys_init(nsys_t *s, const nsys_config_t *cfg, const nsys_port_t *port, const cn_axis_t *inner)
{
    memset(s, 0, sizeof *s);
    s->cfg         = *cfg;
    s->port        = *port;
    s->inner       = inner;
    s->node_id     = cfg->node_id_default;
    s->node_id_cfg = cfg->node_id_default;
    if (cfg->temp_hyst <= 0.0f) {
        s->cfg.temp_hyst = 10.0f;
    }

    cn_axis_t *a   = &s->outer;
    a->dev_type    = inner->dev_type;
    a->ctx         = s;
    a->enable      = o_enable;
    a->disable     = o_disable;
    a->stream      = o_stream;
    a->move_to     = o_move_to;
    a->quick_stop  = o_quick_stop;
    a->clear_fault = o_clear_fault;
    a->is_enabled  = o_is_enabled;
    a->is_moving   = o_is_moving;
    a->position    = o_position;
    a->current     = o_current;
    a->fault       = o_fault;
    a->set_param   = o_set_param;
    a->get_param   = o_get_param;
}

const cn_axis_t *nsys_axis(nsys_t *s)
{
    return &s->outer;
}

void nsys_attach(nsys_t *s, cn_node_t *cn)
{
    s->cn = cn;
    cn_set_ext_cmd(cn, on_cmd, s);
}

bool nsys_load(nsys_t *s, const uint32_t *p, uint32_t n_words)
{
    s->have_saved = false;
    s->n_rejected = 0u;
    if (p == NULL || n_words < 3u) {
        return false;
    }
    const uint32_t n = p[2];
    if (p[0] != NSYS_FMT_MAGIC || p[1] != s->cfg.dev_type || n > NSYS_MAX_PARAMS || 3u + 2u * n != n_words) {
        s->sys_flags |= CP_SYS_PARAMS_REJECT; /* başqa lövhənin / formatın qeydi: toxunma */
        return false;
    }
    /* iki keçid: parametrlər arasındakı asılılıqlar (i_max ≤ i_trip, pos_min < pos_max) ardıcıllıqdan asılı olmasın */
    for (unsigned pass = 0u; pass < 2u; pass++) {
        uint32_t bad = 0u;
        for (uint32_t k = 0u; k < n; k++) {
            const uint32_t id = p[3u + 2u * k];
            if (id > 0xFFu || !o_set_param(s, (uint8_t)id, (int32_t)p[3u + 2u * k + 1u])) {
                bad++;
            }
        }
        s->n_rejected = bad;
    }
    s->node_id = s->node_id_cfg;
    s->sys_flags |= CP_SYS_PARAMS_LOADED;
    if (s->n_rejected != 0u) {
        s->sys_flags |= CP_SYS_PARAMS_REJECT;
    }
    s->have_saved = true;
    s->saved_n    = n_words;
    s->saved_crc  = ps_crc32(0u, p, 4u * n_words);
    return true;
}

uint8_t nsys_node_id(const nsys_t *s)
{
    return s->node_id;
}

void nsys_set_boot_info(nsys_t *s, uint32_t reset_cause, uint32_t crash_pc)
{
    s->reset_cause = reset_cause;
    s->crash_pc    = crash_pc;
}

void nsys_set_flag(nsys_t *s, uint32_t flag, bool on)
{
    if (on) {
        s->sys_flags |= flag;
    } else {
        s->sys_flags &= ~flag;
    }
}

void nsys_tick_1ms(nsys_t *s, const nsys_meas_t *m)
{
    s->ms++;
    s->meas = *m;

    /* 1. Platforma qorumaları -> nüvənin xəta bitləri (şərt davam etdikcə hər tik yenidən) */
    uint32_t f = 0u;
    if (m->driver_fault || (s->sys_flags & (CP_SYS_HSE_FAIL | CP_SYS_ISENSE_FAIL | CP_SYS_DRV_COMM)) != 0u) {
        f |= NSYS_F_DRIVER;
    }
    if (m->temp_present) {
        if (!m->temp_ok) {
            f |= NSYS_F_OVERTEMP; /* sensor qırıqdır: temperaturu bilmirik — təhlükəsiz tərəf */
        } else if (m->temp_c >= s->cfg.temp_max) {
            s->ot_latched = true;
        } else if (m->temp_c < s->cfg.temp_max - s->cfg.temp_hyst) {
            s->ot_latched = false;
        }
        if (s->ot_latched) {
            f |= NSYS_F_OVERTEMP;
        }
    }
    if (s->cfg.vbus_min > 0.0f) {
        s->uv_cnt = (m->vbus < s->cfg.vbus_min) ? (uint8_t)(s->uv_cnt < 255u ? s->uv_cnt + 1u : 255u) : 0u;
        if (s->uv_cnt >= NSYS_VBUS_DEB) {
            f |= NSYS_F_UNDERVOLTAGE;
        }
    }
    if (s->cfg.vbus_max > 0.0f) {
        s->ov_cnt = (m->vbus > s->cfg.vbus_max) ? (uint8_t)(s->ov_cnt < 255u ? s->ov_cnt + 1u : 255u) : 0u;
        if (s->ov_cnt >= NSYS_VBUS_DEB) {
            f |= NSYS_F_OVERVOLTAGE;
        }
    }
    if (f != 0u && s->port.ext_fault != NULL) {
        s->port.ext_fault(s->port.user, f);
    }

    /* 2. Tormoz ardıcıllığı */
    if (s->st == NS_ID_PREP) {
        if (s->timer > 0u) {
            s->timer--;
        }
        if (inner_fault(s) != 0u) {
            go_off(s);
        } else if (s->timer == 0u) {
            if (s->inner->ident_start(s->inner->ctx)) {
                s->st = NS_IDENT;
            } else {
                go_off(s); /* səbəb nüvənin ID_STATE-indədir (CP_IDE_STATE) */
            }
        }
    } else if (s->st != NS_OFF && (!inner_on(s) || inner_fault(s) != 0u)) {
        go_off(s); /* nüvə özü söndü (xəta) və ya identifikasiya bitdi: dərhal tormozla */
    } else if (s->st == NS_ENABLING) {
        if (s->timer > 0u) {
            s->timer--;
        }
        if (s->timer == 0u) {
            s->st = NS_ON;
        }
    } else if (s->st == NS_DISABLING) {
        if (s->timer > 0u) {
            s->timer--;
        }
        if (s->timer == 0u) {
            go_off(s);
        }
    }

    /* 3. Gecikdirilmiş ACK (SAVE / RESET_PARAMS) */
    if (s->save_state == NS_SAVE_DONE) {
        if (s->cn != NULL) {
            cn_ack(s->cn, s->save_op, s->save_ok ? (uint8_t)CP_OK : (uint8_t)CP_ERR_STATE);
        }
        s->save_state = NS_SAVE_IDLE;
    }
}

bool nsys_brake_release(const nsys_t *s)
{
    return s->brake_release;
}

bool nsys_save_take(nsys_t *s, const uint32_t **payload, uint32_t *n_words)
{
    if (s->save_state != NS_SAVE_REQ) {
        return false;
    }
    s->save_state = NS_SAVE_WRITING;
    *payload      = s->payload;
    *n_words      = s->payload_n;
    return true;
}

void nsys_save_done(nsys_t *s, bool ok)
{
    if (s->save_state != NS_SAVE_WRITING) {
        return;
    }
    s->save_ok = ok;
    if (ok) {
        s->have_saved = true;
        s->saved_n    = s->payload_n;
        s->saved_crc  = ps_crc32(0u, s->payload, 4u * s->payload_n);
    } else {
        s->sys_flags |= CP_SYS_STORE_ERR;
    }
    s->save_state = NS_SAVE_DONE;
}

bool nsys_reboot_due(const nsys_t *s)
{
    return s->reboot_req && (int32_t)(s->ms - s->reboot_at) >= 0;
}
