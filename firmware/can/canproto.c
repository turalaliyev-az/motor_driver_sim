#include "canproto.h"

#include <math.h>
#include <string.h>

#define CDEG_PER_RAD 5729.5779513f /* 18000 / π */

/* ---- bayt köməkçiləri (little-endian, CPU-dan asılı olmayaraq) ---- */
static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}
static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)(v >> 24);
}
static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8));
}
static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void put_i16(uint8_t *p, int16_t v) { put_u16(p, (uint16_t)v); }
static void put_i32(uint8_t *p, int32_t v) { put_u32(p, (uint32_t)v); }
static int16_t get_i16(const uint8_t *p) { return (int16_t)get_u16(p); }
static int32_t get_i32(const uint8_t *p) { return (int32_t)get_u32(p); }

static void frame_init(cp_frame_t *f, uint16_t id, uint8_t len)
{
    memset(f, 0, sizeof *f);
    f->id  = id;
    f->len = len;
}

static bool frame_is(const cp_frame_t *f, uint8_t func, uint8_t len)
{
    return CP_ID_FUNC(f->id) == func && f->len == len;
}

/* ---- Kodlama ---- */

void cp_enc_estop(cp_frame_t *f, uint8_t mode)
{
    frame_init(f, CP_ID(CP_FUNC_ESTOP, 0u), 1u);
    f->data[0] = mode;
}

void cp_enc_stream(cp_frame_t *f, uint8_t group, const cp_stream_t *s)
{
    frame_init(f, CP_ID(CP_FUNC_STREAM, group), 8u);
    for (unsigned i = 0u; i < CP_STREAM_SLOTS; i++) {
        put_i16(&f->data[2u * i], s->pos[i]);
    }
    f->data[6] = s->seq;
    f->data[7] = s->period;
}

void cp_enc_status(cp_frame_t *f, uint8_t node, const cp_status_t *s)
{
    frame_init(f, CP_ID(CP_FUNC_STATUS, node), 7u);
    put_i16(&f->data[0], s->pos);
    put_i16(&f->data[2], s->current_ma);
    f->data[4] = s->seq;
    f->data[5] = s->state;
    f->data[6] = s->fault;
}

void cp_enc_cmd(cp_frame_t *f, uint8_t node, const cp_cmd_t *c)
{
    switch (c->op) {
    case CP_CMD_ENABLE:
        frame_init(f, CP_ID(CP_FUNC_CMD, node), 2u);
        f->data[1] = c->mode;
        break;
    case CP_CMD_MOVE_TO:
        frame_init(f, CP_ID(CP_FUNC_CMD, node), 5u);
        put_i32(&f->data[1], c->pos);
        break;
    default:
        frame_init(f, CP_ID(CP_FUNC_CMD, node), 1u);
        break;
    }
    f->data[0] = c->op;
}

void cp_enc_ack(cp_frame_t *f, uint8_t node, const cp_ack_t *a)
{
    frame_init(f, CP_ID(CP_FUNC_ACK, node), 2u);
    f->data[0] = a->op;
    f->data[1] = a->result;
}

void cp_enc_preq(cp_frame_t *f, uint8_t node, const cp_preq_t *p)
{
    frame_init(f, CP_ID(CP_FUNC_PREQ, node), p->write ? 6u : 2u);
    f->data[0] = p->write ? 1u : 0u;
    f->data[1] = p->param;
    if (p->write) {
        put_i32(&f->data[2], p->value);
    }
}

void cp_enc_presp(cp_frame_t *f, uint8_t node, const cp_presp_t *p)
{
    frame_init(f, CP_ID(CP_FUNC_PRESP, node), 6u);
    f->data[0] = p->param;
    f->data[1] = p->result;
    put_i32(&f->data[2], p->value);
}

void cp_enc_info(cp_frame_t *f, uint8_t node, const cp_info_t *i)
{
    frame_init(f, CP_ID(CP_FUNC_INFO, node), 8u);
    f->data[0] = i->dev_type;
    f->data[1] = i->proto_ver;
    f->data[2] = i->state;
    f->data[3] = i->fault;
    put_i32(&f->data[4], i->pos);
}

/* ---- Açma ---- */

bool cp_dec_estop(const cp_frame_t *f, uint8_t *mode)
{
    if (f->id != CP_ID(CP_FUNC_ESTOP, 0u) || f->len != 1u) {
        return false;
    }
    *mode = f->data[0];
    return true;
}

bool cp_dec_stream(const cp_frame_t *f, cp_stream_t *s)
{
    if (!frame_is(f, CP_FUNC_STREAM, 8u) || f->data[7] == 0u) {
        return false;
    }
    for (unsigned i = 0u; i < CP_STREAM_SLOTS; i++) {
        s->pos[i] = get_i16(&f->data[2u * i]);
    }
    s->seq    = f->data[6];
    s->period = f->data[7];
    return true;
}

bool cp_dec_status(const cp_frame_t *f, cp_status_t *s)
{
    if (!frame_is(f, CP_FUNC_STATUS, 7u)) {
        return false;
    }
    s->pos        = get_i16(&f->data[0]);
    s->current_ma = get_i16(&f->data[2]);
    s->seq        = f->data[4];
    s->state      = f->data[5];
    s->fault      = f->data[6];
    return true;
}

bool cp_dec_cmd(const cp_frame_t *f, cp_cmd_t *c)
{
    if (CP_ID_FUNC(f->id) != CP_FUNC_CMD || f->len < 1u) {
        return false;
    }
    memset(c, 0, sizeof *c);
    c->op = f->data[0];
    switch (c->op) {
    case CP_CMD_ENABLE:
        if (f->len != 2u) {
            return false;
        }
        c->mode = f->data[1];
        return true;
    case CP_CMD_MOVE_TO:
        if (f->len != 5u) {
            return false;
        }
        c->pos = get_i32(&f->data[1]);
        return true;
    default:
        return f->len == 1u;
    }
}

bool cp_dec_ack(const cp_frame_t *f, cp_ack_t *a)
{
    if (!frame_is(f, CP_FUNC_ACK, 2u)) {
        return false;
    }
    a->op     = f->data[0];
    a->result = f->data[1];
    return true;
}

bool cp_dec_preq(const cp_frame_t *f, cp_preq_t *p)
{
    if (CP_ID_FUNC(f->id) != CP_FUNC_PREQ || f->len < 2u) {
        return false;
    }
    p->write = (f->data[0] != 0u);
    p->param = f->data[1];
    if (p->write) {
        if (f->len != 6u) {
            return false;
        }
        p->value = get_i32(&f->data[2]);
    } else {
        if (f->len != 2u) {
            return false;
        }
        p->value = 0;
    }
    return true;
}

bool cp_dec_presp(const cp_frame_t *f, cp_presp_t *p)
{
    if (!frame_is(f, CP_FUNC_PRESP, 6u)) {
        return false;
    }
    p->param  = f->data[0];
    p->result = f->data[1];
    p->value  = get_i32(&f->data[2]);
    return true;
}

bool cp_dec_info(const cp_frame_t *f, cp_info_t *i)
{
    if (!frame_is(f, CP_FUNC_INFO, 8u)) {
        return false;
    }
    i->dev_type  = f->data[0];
    i->proto_ver = f->data[1];
    i->state     = f->data[2];
    i->fault     = f->data[3];
    i->pos       = get_i32(&f->data[4]);
    return true;
}

/* ---- Vahidlər ---- */

int32_t cp_rad_to_cdeg(float rad)
{
    return (int32_t)lroundf(rad * CDEG_PER_RAD);
}

float cp_cdeg_to_rad(int32_t cdeg)
{
    return (float)cdeg / CDEG_PER_RAD;
}
