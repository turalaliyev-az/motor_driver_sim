#include "can_master.h"

#include <string.h>

void cm_init(cm_master_t *m, uint8_t n_joints, uint8_t period_100us, cp_send_fn send, void *user)
{
    memset(m, 0, sizeof *m);
    m->n_joints = (n_joints > CM_MAX_JOINTS) ? (uint8_t)CM_MAX_JOINTS : n_joints;
    m->period   = period_100us;
    m->send     = send;
    m->user     = user;
    for (unsigned i = 0u; i < CM_MAX_JOINTS; i++) {
        m->j[i].last_result = CM_RESULT_PENDING;
    }
}

static cm_joint_t *joint_from_id(cm_master_t *m, uint16_t id)
{
    const uint8_t node = CP_ID_NODE(id);
    if (node < 1u || node > m->n_joints) {
        return NULL;
    }
    return &m->j[node - 1u];
}

void cm_rx(cm_master_t *m, const cp_frame_t *f)
{
    cm_joint_t *j = joint_from_id(m, f->id);
    if (j == NULL) {
        return;
    }

    switch (CP_ID_FUNC(f->id)) {
    case CP_FUNC_INFO: {
        cp_info_t i;
        if (!cp_dec_info(f, &i)) {
            m->n_bad++;
            return;
        }
        if (!j->present) {
            j->target = i.pos; /* ilk tanışlıq: stream cari mövqedən başlasın */
        }
        j->present  = true;
        j->dev_type = i.dev_type;
        j->state    = i.state;
        j->fault    = i.fault;
        j->pos      = i.pos; /* tam dəyər: açma xətasını sıfırlayır */
        j->last_rx_ms = m->ms;
        break;
    }
    case CP_FUNC_STATUS: {
        cp_status_t s;
        if (!cp_dec_status(f, &s)) {
            m->n_bad++;
            return;
        }
        j->pos        = cp_unwrap16(j->pos, s.pos);
        j->current_ma = s.current_ma;
        j->status_seq = s.seq;
        j->state      = s.state;
        j->fault      = s.fault;
        j->last_rx_ms = m->ms;
        j->n_status++;
        break;
    }
    case CP_FUNC_ACK: {
        cp_ack_t a;
        if (!cp_dec_ack(f, &a)) {
            m->n_bad++;
            return;
        }
        if (j->pend && j->pend_func == CP_FUNC_CMD && j->pend_key == a.op) {
            j->pend        = false;
            j->last_result = a.result;
        }
        break;
    }
    case CP_FUNC_PRESP: {
        cp_presp_t p;
        if (!cp_dec_presp(f, &p)) {
            m->n_bad++;
            return;
        }
        if (j->pend && j->pend_func == CP_FUNC_PREQ && j->pend_key == p.param) {
            j->pend        = false;
            j->last_result = p.result;
            j->last_value  = p.value;
        }
        break;
    }
    default:
        break;
    }
}

void cm_tick_1ms(cm_master_t *m)
{
    m->ms++;
    for (unsigned i = 0u; i < m->n_joints; i++) {
        cm_joint_t *j = &m->j[i];
        if (!j->pend || (int32_t)(m->ms - j->pend_deadline) < 0) {
            continue;
        }
        if (j->pend_tries < CM_MAX_TRIES) {
            m->send(m->user, &j->pend_frame); /* cavab gəlmədi: təkrar göndər */
            j->pend_tries++;
            j->pend_deadline = m->ms + CM_RETRY_MS;
            j->n_retry++;
        } else {
            j->pend        = false;
            j->last_result = CM_RESULT_TIMEOUT;
            j->n_timeout++;
        }
    }
}

void cm_send_stream(cm_master_t *m)
{
    const unsigned groups = (m->n_joints + CP_STREAM_SLOTS - 1u) / CP_STREAM_SLOTS;
    for (unsigned g = 0u; g < groups; g++) {
        cp_stream_t s;
        for (unsigned k = 0u; k < CP_STREAM_SLOTS; k++) {
            const unsigned node = g * CP_STREAM_SLOTS + k + 1u;
            s.pos[k] = (node <= m->n_joints) ? cp_wrap16(m->j[node - 1u].target) : (int16_t)0;
        }
        s.seq    = m->seq;
        s.period = m->period;
        cp_frame_t f;
        cp_enc_stream(&f, (uint8_t)g, &s);
        m->send(m->user, &f);
    }
    m->seq++;
}

static bool start_request(cm_master_t *m, uint8_t node, const cp_frame_t *f, uint8_t func, uint8_t key)
{
    if (node < 1u || node > m->n_joints) {
        return false;
    }
    cm_joint_t *j = &m->j[node - 1u];
    if (j->pend) {
        return false;
    }
    j->pend          = true;
    j->pend_frame    = *f;
    j->pend_func     = func;
    j->pend_key      = key;
    j->pend_tries    = 1u;
    j->pend_deadline = m->ms + CM_RETRY_MS;
    j->last_result   = CM_RESULT_PENDING;
    m->send(m->user, f);
    return true;
}

bool cm_command(cm_master_t *m, uint8_t node, const cp_cmd_t *c)
{
    cp_frame_t f;
    cp_enc_cmd(&f, node, c);
    return start_request(m, node, &f, CP_FUNC_CMD, c->op);
}

bool cm_param(cm_master_t *m, uint8_t node, bool write, uint8_t param, int32_t value)
{
    const cp_preq_t p = {write, param, value};
    cp_frame_t      f;
    cp_enc_preq(&f, node, &p);
    return start_request(m, node, &f, CP_FUNC_PREQ, param);
}

bool cm_busy(const cm_master_t *m, uint8_t node)
{
    return node >= 1u && node <= m->n_joints && m->j[node - 1u].pend;
}

void cm_estop(cm_master_t *m, uint8_t mode)
{
    cp_frame_t f;
    cp_enc_estop(&f, mode);
    m->send(m->user, &f);
}
