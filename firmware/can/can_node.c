#include "can_node.h"

#include <math.h>
#include <string.h>

#define TICK_S 0.001f

void cn_init(cn_node_t *n, uint8_t node_id, const cn_axis_t *axis, cp_send_fn send, void *user)
{
    memset(n, 0, sizeof *n);
    n->node_id    = node_id;
    n->axis       = axis;
    n->send       = send;
    n->user       = user;
    n->status_div = CN_DEFAULT_STATUS_DIV;
    n->max_jump   = CN_DEFAULT_MAX_JUMP;
    n->extrap_periods = CN_EXTRAP_PERIODS;
}

void cn_set_ext_cmd(cn_node_t *n, cn_cmd_fn fn, void *ctx)
{
    n->ext_cmd = fn;
    n->ext_ctx = ctx;
}

uint8_t cn_state(const cn_node_t *n)
{
    const cn_axis_t *a = n->axis;
    uint8_t          s = n->flags;
    if (a->is_enabled(a->ctx)) {
        s |= CP_ST_ENABLED;
    }
    if (a->fault(a->ctx) != 0u) {
        s |= CP_ST_FAULT;
    }
    if (n->streaming) {
        s |= CP_ST_STREAMING;
    }
    if (a->is_moving(a->ctx)) {
        s |= CP_ST_MOVING;
    }
    return s;
}

static void send_status(const cn_node_t *n)
{
    const cn_axis_t *a  = n->axis;
    float            ma = a->current(a->ctx) * 1000.0f;
    if (ma > 32767.0f) {
        ma = 32767.0f;
    } else if (ma < -32767.0f) {
        ma = -32767.0f;
    }
    cp_status_t s;
    s.pos        = cp_wrap16(cp_rad_to_cdeg(a->position(a->ctx)));
    s.current_ma = (int16_t)lroundf(ma);
    s.seq        = n->last_seq;
    s.state      = cn_state(n);
    s.fault      = a->fault(a->ctx);

    cp_frame_t f;
    cp_enc_status(&f, n->node_id, &s);
    n->send(n->user, &f);
}

static void send_info(const cn_node_t *n)
{
    const cn_axis_t *a = n->axis;
    cp_info_t        i;
    i.dev_type  = a->dev_type;
    i.proto_ver = CP_PROTO_VERSION;
    i.state     = cn_state(n);
    i.fault     = a->fault(a->ctx);
    i.pos       = cp_rad_to_cdeg(a->position(a->ctx));

    cp_frame_t f;
    cp_enc_info(&f, n->node_id, &i);
    n->send(n->user, &f);
}

static void send_ack(const cn_node_t *n, uint8_t op, uint8_t result)
{
    const cp_ack_t ack = {op, result};
    cp_frame_t     f;
    cp_enc_ack(&f, n->node_id, &ack);
    n->send(n->user, &f);
}

void cn_ack(const cn_node_t *n, uint8_t op, uint8_t result)
{
    send_ack(n, op, result);
}

/* ------------------------------------------------------------------------- */

static void on_stream(cn_node_t *n, const cp_frame_t *f)
{
    cp_stream_t s;
    if (CP_ID_NODE(f->id) != cp_stream_group(n->node_id)) {
        return; /* başqa qrupun çərçivəsi */
    }
    if (!cp_dec_stream(f, &s)) {
        n->n_bad++;
        return;
    }

    /* Ardıcıllıq nömrəsi: təkrar gələni at, itəni say. */
    if (n->have_seq) {
        const uint8_t gap = (uint8_t)(s.seq - n->last_seq);
        if (gap == 0u) {
            n->n_dup++;
            return;
        }
        n->n_lost += (uint32_t)(gap - 1u);
    }
    n->have_seq = true;
    n->last_seq = s.seq;
    n->n_stream++;

    const cn_axis_t *a = n->axis;
    if (a->is_enabled(a->ctx) && a->fault(a->ctx) == 0u) {
        const int16_t w = s.pos[cp_stream_slot(n->node_id)];
        const bool    was_streaming = n->streaming;
        bool          accept;

        if (!n->streaming) {
            /* Stream-ə qoşulma: hədəf cari mövqeyə yaxın olmalıdır, yoxsa sıçrayış olar. */
            const float   cur_rad = a->position(a->ctx);
            const int32_t cur     = cp_rad_to_cdeg(cur_rad);
            const int32_t tgt     = cp_unwrap16(cur, w);
            const int32_t diff    = tgt - cur;
            accept                = (diff <= n->max_jump && diff >= -n->max_jump);
            if (accept) {
                n->streaming = true;
                n->flags     = 0u;
                n->ref       = tgt;
                n->sp        = cur_rad;
            } else {
                if ((n->flags & CP_ST_REJECTED) == 0u) {
                    n->n_rejected++;
                }
                n->flags |= CP_ST_REJECTED;
            }
        } else {
            n->ref = cp_unwrap16(n->ref, w);
            accept = true;
        }

        if (accept) {
            /* Növbəti seqment: cari nöqtədən yeni hədəfə bir stream periodunda. Çərçivə vaxtından
             * ƏVVƏL gəlibsə (master jitter-i: iki çərçivə eyni ms-də), əvvəlki seqmentin qalan vaxtı
             * da əlavə olunur — yoxsa sürət bir anlıq 2–3 qat artır və açıq döngülü step motor
             * addım itirir. Müntəzəm axında qalan vaxt 0-dır və davranış dəyişmir. */
            const uint32_t elapsed = n->seg_ticks * 10u;
            const uint32_t rem     = (was_streaming && elapsed < n->seg_period) ? n->seg_period - elapsed : 0u;
            uint32_t       T       = rem + s.period;
            if (T > 255u) {
                T = 255u;
            }
            n->period     = s.period;
            n->seg_period = (uint8_t)T;
            n->seg_T      = (float)T * 1e-4f;
            n->seg_start  = n->sp;
            n->seg_target = cp_cdeg_to_rad(n->ref);
            n->seg_vel    = (n->seg_target - n->sp) / n->seg_T;
            n->seg_ticks  = 0u;
            n->ticks_since_frame = 0u;
        }
    }

    if ((s.seq % n->status_div) == 0u) {
        send_status(n);
    }
}

static void cancel_enable(cn_node_t *n)
{
    if (n->en_pending) {
        n->en_pending = false;
        send_ack(n, CP_CMD_ENABLE, CP_ERR_STATE);
    }
}

static void on_cmd(cn_node_t *n, const cp_frame_t *f)
{
    const cn_axis_t *a = n->axis;
    cp_cmd_t         c;
    if (!cp_dec_cmd(f, &c)) {
        n->n_bad++;
        send_ack(n, f->len > 0u ? f->data[0] : 0u, CP_ERR_ARG);
        return;
    }

    uint8_t r = CP_OK;
    switch (c.op) {
    case CP_CMD_ENABLE:
        /* Artıq aktivdirsə heç nə etmə: təkrar gələn ENABLE zərərsizdir. */
        if (c.mode != CP_MODE_POSITION) {
            r = CP_ERR_UNSUPPORTED;
        } else if (a->fault(a->ctx) != 0u) {
            r = CP_ERR_FAULT;
        } else if (!a->is_enabled(a->ctx)) {
            n->streaming = false;
            n->flags     = 0u;
            if (!a->enable(a->ctx)) {
                r = CP_ERR_STATE;
            } else if (!a->is_enabled(a->ctx)) {
                n->en_pending = true; /* ACK cn_tick_1ms-də, oynaq aktiv olanda */
                n->en_wait    = 0u;
                return;
            }
        }
        break;
    case CP_CMD_DISABLE:
        cancel_enable(n);
        n->streaming = false;
        a->disable(a->ctx);
        break;
    case CP_CMD_MOVE_TO:
        if (!a->is_enabled(a->ctx)) {
            r = CP_ERR_STATE;
        } else {
            n->streaming = false;
            if (!a->move_to(a->ctx, cp_cdeg_to_rad(c.pos))) {
                r = CP_ERR_ARG;
            }
        }
        break;
    case CP_CMD_QUICK_STOP:
        n->streaming = false;
        if (a->is_enabled(a->ctx)) {
            a->quick_stop(a->ctx);
        }
        break;
    case CP_CMD_CLEAR_FAULT:
        a->clear_fault(a->ctx);
        n->flags = 0u;
        break;
    case CP_CMD_REQ_INFO:
        send_info(n);
        break;
    default:
        r = (n->ext_cmd != NULL) ? n->ext_cmd(n->ext_ctx, c.op) : (uint8_t)CP_ERR_UNSUPPORTED;
        if (r == CN_ACK_DEFERRED) {
            return; /* ACK-ı platforma icra bitəndə göndərəcək */
        }
        break;
    }
    send_ack(n, c.op, r);
}

static void on_preq(cn_node_t *n, const cp_frame_t *f)
{
    const cn_axis_t *a = n->axis;
    cp_preq_t        p;
    if (!cp_dec_preq(f, &p)) {
        n->n_bad++;
        return;
    }
    cp_presp_t r = {p.param, CP_OK, 0};

    switch (p.param) {
    case CP_PAR_STATUS_DIV:
        if (p.write) {
            if (p.value >= 1 && p.value <= 16) {
                n->status_div = (uint8_t)p.value;
            } else {
                r.result = CP_ERR_ARG;
            }
        }
        r.value = n->status_div;
        break;
    case CP_PAR_MAX_JUMP:
        if (p.write) {
            if (p.value >= 0 && p.value <= 36000) {
                n->max_jump = p.value;
            } else {
                r.result = CP_ERR_ARG;
            }
        }
        r.value = n->max_jump;
        break;
    case CP_PAR_EXTRAP:
        if (p.write) {
            if (p.value >= 1 && p.value <= 20) {
                n->extrap_periods = (uint8_t)p.value;
            } else {
                r.result = CP_ERR_ARG;
            }
        }
        r.value = n->extrap_periods;
        break;
    default:
        if (!a->get_param(a->ctx, p.param, &r.value)) {
            r.result = CP_ERR_UNSUPPORTED;
        } else if (p.write) {
            if (!a->set_param(a->ctx, p.param, p.value)) {
                r.result = CP_ERR_ARG;
            }
            (void)a->get_param(a->ctx, p.param, &r.value);
        }
        break;
    }

    cp_frame_t out;
    cp_enc_presp(&out, n->node_id, &r);
    n->send(n->user, &out);
}

static void on_estop(cn_node_t *n, const cp_frame_t *f)
{
    const cn_axis_t *a = n->axis;
    uint8_t          mode;
    if (!cp_dec_estop(f, &mode)) {
        n->n_bad++;
        return;
    }
    n->streaming = false;
    cancel_enable(n);
    if (mode == CP_ESTOP_OFF || !a->is_enabled(a->ctx)) {
        /* aktiv deyil: aktivləşmə (tormoz açılır) və ya identifikasiya gedirsə də dayansın */
        a->disable(a->ctx);
    } else {
        a->quick_stop(a->ctx);
    }
}

void cn_rx(cn_node_t *n, const cp_frame_t *f)
{
    const uint8_t func = CP_ID_FUNC(f->id);
    const uint8_t node = CP_ID_NODE(f->id);

    switch (func) {
    case CP_FUNC_ESTOP:
        on_estop(n, f);
        break;
    case CP_FUNC_STREAM:
        on_stream(n, f);
        break;
    case CP_FUNC_CMD:
        if (node == n->node_id) {
            on_cmd(n, f);
        }
        break;
    case CP_FUNC_PREQ:
        if (node == n->node_id) {
            on_preq(n, f);
        }
        break;
    default:
        break; /* digər node-ların cavabları */
    }
}

void cn_tick_1ms(cn_node_t *n)
{
    const cn_axis_t *a = n->axis;

    n->ms++;
    if (n->en_pending) {
        if (a->is_enabled(a->ctx)) {
            n->en_pending = false;
            send_ack(n, CP_CMD_ENABLE, CP_OK);
        } else if (a->fault(a->ctx) != 0u) {
            n->en_pending = false;
            send_ack(n, CP_CMD_ENABLE, CP_ERR_FAULT);
        } else if (++n->en_wait >= CN_ENABLE_TIMEOUT_MS) {
            n->en_pending = false;
            send_ack(n, CP_CMD_ENABLE, CP_ERR_STATE);
        }
    }
    if ((int32_t)(n->ms - n->info_next_ms) >= 0) {
        send_info(n);
        n->info_next_ms = n->ms + CN_INFO_PERIOD_MS;
    }

    if (!n->streaming) {
        return;
    }
    if (!a->is_enabled(a->ctx) || a->fault(a->ctx) != 0u) {
        n->streaming = false;
        return;
    }

    n->seg_ticks++;
    n->ticks_since_frame++;
    const uint32_t elapsed = n->seg_ticks * 10u; /* 0.1 ms vahidində */
    const float    tau     = (float)n->seg_ticks * TICK_S;
    /* watchdog son çərçivədən sayılır: (1 + EXTRAP) stream periodu */
    const uint32_t silent = n->ticks_since_frame * 10u;
    if (silent > (uint32_t)n->period * (1u + n->extrap_periods)) {
        /* Stream kəsilib (master dondu, kabel qopdu ...): özün dayan. */
        n->streaming = false;
        n->flags |= CP_ST_TIMEOUT;
        n->n_timeout++;
        a->quick_stop(a->ctx);
        return;
    }
    if (elapsed <= n->seg_period) {
        n->sp = n->seg_start + n->seg_vel * tau; /* interpolyasiya */
    } else {
        n->sp = n->seg_target + n->seg_vel * (tau - n->seg_T); /* çərçivə gecikdi: ekstrapolyasiya */
    }
    a->stream(a->ctx, n->sp, n->seg_vel);
}
