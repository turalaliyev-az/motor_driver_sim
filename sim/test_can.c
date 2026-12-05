/*
 * test_can — canproto / can_node / can_master üçün unit testlər.
 * Motor əvəzinə saxta "axis" istifadə olunur: protokolun məntiqi təcrid olunmuş yoxlanılır.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "can_master.h"
#include "can_node.h"
#include "canproto.h"

static int n_pass, n_fail;

#define CHECK(cond)                                                     \
    do {                                                                \
        if (cond) {                                                     \
            n_pass++;                                                   \
        } else {                                                        \
            n_fail++;                                                   \
            printf("  UĞURSUZ: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        }                                                               \
    } while (0)

/* ---------------- göndərilən çərçivələri tut ---------------- */
static cp_frame_t sent[64];
static int        n_sent;

static void capture(void *u, const cp_frame_t *f)
{
    (void)u;
    if (n_sent < 64) {
        sent[n_sent] = *f;
    }
    n_sent++;
}

static const cp_frame_t *last_of(uint8_t func)
{
    for (int i = n_sent - 1; i >= 0; i--) {
        if (CP_ID_FUNC(sent[i].id) == func) {
            return &sent[i];
        }
    }
    return NULL;
}

/* ---------------- saxta motor ---------------- */
typedef struct {
    bool    en;
    uint8_t fault;
    float   pos;
    int     n_enable, n_disable, n_qs, n_move, n_stream;
    float   st_pos, st_vel;
} fake_t;

static bool    f_enable(void *c) { fake_t *f = c; f->en = true; f->n_enable++; return true; }
static void    f_disable(void *c) { fake_t *f = c; f->en = false; f->n_disable++; }
static void    f_stream(void *c, float p, float v) { fake_t *f = c; f->st_pos = p; f->st_vel = v; f->n_stream++; }
static bool    f_move(void *c, float p) { fake_t *f = c; f->n_move++; f->pos = p; return true; }
static void    f_qs(void *c) { ((fake_t *)c)->n_qs++; }
static void    f_clear(void *c) { ((fake_t *)c)->fault = 0; }
static bool    f_is_en(void *c) { return ((fake_t *)c)->en; }
static bool    f_moving(void *c) { (void)c; return false; }
static float   f_pos(void *c) { return ((fake_t *)c)->pos; }
static float   f_cur(void *c) { (void)c; return 1.234f; }
static uint8_t f_fault(void *c) { return ((fake_t *)c)->fault; }
static int32_t f_vmax = 9000;
static bool    f_set(void *c, uint8_t id, int32_t v) { (void)c; if (id != CP_PAR_VEL_MAX || v <= 0) return false; f_vmax = v; return true; }
static bool    f_get(void *c, uint8_t id, int32_t *v) { (void)c; if (id != CP_PAR_VEL_MAX) return false; *v = f_vmax; return true; }

static void fake_bind(cn_axis_t *ax, fake_t *f)
{
    memset(f, 0, sizeof *f);
    ax->dev_type = CP_DEV_DC;
    ax->ctx = f;
    ax->enable = f_enable; ax->disable = f_disable; ax->stream = f_stream; ax->move_to = f_move;
    ax->quick_stop = f_qs; ax->clear_fault = f_clear; ax->is_enabled = f_is_en; ax->is_moving = f_moving;
    ax->position = f_pos; ax->current = f_cur; ax->fault = f_fault; ax->set_param = f_set; ax->get_param = f_get;
}

static void stream_frame(cp_frame_t *f, uint8_t group, int32_t p0, int32_t p1, int32_t p2, uint8_t seq)
{
    cp_stream_t s = {{cp_wrap16(p0), cp_wrap16(p1), cp_wrap16(p2)}, seq, 20u}; /* 2.0 ms */
    cp_enc_stream(f, group, &s);
}

/* ========================================================================= */

static void test_unwrap(void)
{
    printf("16-bit sarılma / açılma\n");
    CHECK(cp_unwrap16(0, 100) == 100);
    CHECK(cp_unwrap16(32000, cp_wrap16(33000)) == 33000);   /* +327.67° sərhədini keçir */
    CHECK(cp_unwrap16(-32000, cp_wrap16(-33000)) == -33000);
    CHECK(cp_unwrap16(100000, cp_wrap16(100500)) == 100500); /* 1000°, çox dövrlü */
    CHECK(cp_unwrap16(0, cp_wrap16(40000)) == 40000 - 65536); /* fərq >327° — qeyri-müəyyən (sənədləşmiş limit) */
    int ok = 1;
    for (int32_t v = -2000000; v <= 2000000; v += 997) {
        for (int32_t d = -32000; d <= 32000; d += 8000) {
            if (cp_unwrap16(v - d, cp_wrap16(v)) != v) {
                ok = 0;
            }
        }
    }
    CHECK(ok);
}

static void test_codec(void)
{
    printf("Kodlama / açma\n");
    cp_frame_t f;

    cp_stream_t s = {{-12345, 0, 32767}, 200u, 20u}, s2;
    cp_enc_stream(&f, 5u, &s);
    CHECK(f.id == 0x085 && f.len == 8);
    CHECK(cp_dec_stream(&f, &s2) && memcmp(&s, &s2, sizeof s) == 0);
    f.data[7] = 0; /* period = 0 qəbul olunmaz */
    CHECK(!cp_dec_stream(&f, &s2));

    cp_status_t st = {-300, -1500, 7u, 0x25u, 3u}, st2;
    cp_enc_status(&f, 6u, &st);
    CHECK(f.id == 0x106 && f.len == 7);
    CHECK(cp_dec_status(&f, &st2) && st2.pos == -300 && st2.current_ma == -1500 && st2.seq == 7 &&
          st2.state == 0x25 && st2.fault == 3);
    f.len = 8;
    CHECK(!cp_dec_status(&f, &st2)); /* səhv uzunluq rədd edilir */

    cp_cmd_t c = {CP_CMD_MOVE_TO, 0, -1234567}, c2;
    cp_enc_cmd(&f, 3u, &c);
    CHECK(f.id == 0x183 && f.len == 5 && cp_dec_cmd(&f, &c2) && c2.pos == -1234567);
    f.len = 3;
    CHECK(!cp_dec_cmd(&f, &c2));

    cp_preq_t p = {true, CP_PAR_VEL_MAX, 123456}, p2;
    cp_enc_preq(&f, 9u, &p);
    CHECK(cp_dec_preq(&f, &p2) && p2.write && p2.param == CP_PAR_VEL_MAX && p2.value == 123456);

    cp_info_t i = {CP_DEV_STEPPER, CP_PROTO_VERSION, 1u, 0u, -7200000}, i2;
    cp_enc_info(&f, 126u, &i);
    CHECK(f.id == 0x3FE && cp_dec_info(&f, &i2) && i2.pos == -7200000 && i2.dev_type == CP_DEV_STEPPER);

    CHECK(cp_stream_group(1) == 0 && cp_stream_slot(1) == 0);
    CHECK(cp_stream_group(3) == 0 && cp_stream_slot(3) == 2);
    CHECK(cp_stream_group(4) == 1 && cp_stream_slot(4) == 0);
    CHECK(cp_stream_group(126) == 41 && cp_stream_slot(126) == 2);

    int ok = 1;
    for (int32_t v = -3600000; v <= 3600000; v += 7) {
        if (cp_rad_to_cdeg(cp_cdeg_to_rad(v)) != v) {
            ok = 0;
        }
    }
    CHECK(ok); /* ±36000°-də cdeg <-> rad itkisizdir */
}

static void test_node(void)
{
    printf("Node məntiqi\n");
    cn_axis_t  ax;
    fake_t     fk;
    cn_node_t  n;
    cp_frame_t f;
    fake_bind(&ax, &fk);
    cn_init(&n, 2u, &ax, capture, NULL);
    n_sent = 0;

    cn_tick_1ms(&n);
    CHECK(n_sent == 1 && CP_ID_FUNC(sent[0].id) == CP_FUNC_INFO); /* açılışda INFO */

    /* ENABLE iki dəfə: motor bir dəfə aktivləşir, hər iki ACK OK */
    const cp_cmd_t en = {CP_CMD_ENABLE, CP_MODE_POSITION, 0};
    cp_enc_cmd(&f, 2u, &en);
    cn_rx(&n, &f);
    cn_rx(&n, &f);
    cp_ack_t a;
    CHECK(fk.n_enable == 1);
    CHECK(cp_dec_ack(last_of(CP_FUNC_ACK), &a) && a.op == CP_CMD_ENABLE && a.result == CP_OK);

    /* başqa node-a gedən komanda nəzərə alınmır */
    const cp_cmd_t dis = {CP_CMD_DISABLE, 0, 0};
    cp_enc_cmd(&f, 3u, &dis);
    cn_rx(&n, &f);
    CHECK(fk.en && fk.n_disable == 0);

    /* Stream: cari mövqedən 5° uzaq hədəf rədd edilir */
    fk.pos = 0.0f;
    stream_frame(&f, 0u, 0, 500, 0, 10u);
    cn_rx(&n, &f);
    CHECK(!n.streaming && (cn_state(&n) & CP_ST_REJECTED));
    /* 1° — qəbul */
    stream_frame(&f, 0u, 0, 100, 0, 11u);
    cn_rx(&n, &f);
    CHECK(n.streaming && !(cn_state(&n) & CP_ST_REJECTED));
    /* İnterpolyasiya: 2 ms-də 0 -> 1°, yəni 1 ms-də 0.5° */
    cn_tick_1ms(&n);
    CHECK(fabsf(fk.st_pos - cp_cdeg_to_rad(50)) < 1e-6f);
    CHECK(fabsf(fk.st_vel - cp_cdeg_to_rad(100) / 0.002f) < 1e-3f);
    cn_tick_1ms(&n);
    CHECK(fabsf(fk.st_pos - cp_cdeg_to_rad(100)) < 1e-6f);

    /* Təkrar çərçivə (eyni seq) atılır */
    const float before = n.seg_target;
    stream_frame(&f, 0u, 0, 300, 0, 11u);
    cn_rx(&n, &f);
    CHECK(n.n_dup == 1 && n.seg_target == before);

    /* İtən çərçivə: seq 11 -> 13 */
    stream_frame(&f, 0u, 0, 140, 0, 13u);
    cn_rx(&n, &f);
    CHECK(n.n_lost == 1 && n.ref == 140);

    /* STATUS: seq % status_div == 0 olanda (default 2); 13 tək ədəddir -> göndərilmir */
    n_sent = 0;
    stream_frame(&f, 0u, 0, 150, 0, 14u);
    cn_rx(&n, &f);
    cp_status_t st;
    CHECK(last_of(CP_FUNC_STATUS) != NULL && cp_dec_status(last_of(CP_FUNC_STATUS), &st) &&
          st.seq == 14 && st.current_ma == 1234 && (st.state & CP_ST_STREAMING));

    /* 13 və 14 eyni ms-də gəldi (master jitter-i): seqment 4 ms-ə uzanır, sürət iki qat artmır */
    CHECK(n.seg_period == 40u && fabsf(n.seg_vel - cp_cdeg_to_rad(50) / 0.004f) < 1e-3f);

    /* Stream kəsilir: 2 ms period + 2 period ekstrapolyasiya = 6 ms, sonra quick stop */
    for (int i = 0; i < 6; i++) {
        cn_tick_1ms(&n);
    }
    CHECK(n.streaming && fk.n_qs == 0);
    cn_tick_1ms(&n);
    CHECK(!n.streaming && fk.n_qs == 1 && (cn_state(&n) & CP_ST_TIMEOUT));

    /* Parametrlər */
    n_sent = 0;
    cp_preq_t  pq = {true, CP_PAR_STATUS_DIV, 3};
    cp_presp_t pr;
    cp_enc_preq(&f, 2u, &pq);
    cn_rx(&n, &f);
    CHECK(cp_dec_presp(last_of(CP_FUNC_PRESP), &pr) && pr.result == CP_OK && pr.value == 3);
    pq.value = 0;
    cp_enc_preq(&f, 2u, &pq);
    cn_rx(&n, &f);
    CHECK(cp_dec_presp(last_of(CP_FUNC_PRESP), &pr) && pr.result == CP_ERR_ARG && pr.value == 3);
    pq = (cp_preq_t){true, CP_PAR_VEL_MAX, 4500};
    cp_enc_preq(&f, 2u, &pq);
    cn_rx(&n, &f);
    CHECK(cp_dec_presp(last_of(CP_FUNC_PRESP), &pr) && pr.result == CP_OK && pr.value == 4500);
    pq = (cp_preq_t){false, 0x7E, 0};
    cp_enc_preq(&f, 2u, &pq);
    cn_rx(&n, &f);
    CHECK(cp_dec_presp(last_of(CP_FUNC_PRESP), &pr) && pr.result == CP_ERR_UNSUPPORTED);

    /* EXTRAP: real-vaxtsız master (PC) üçün uzun ekstrapolyasiya, 1..20 period */
    pq = (cp_preq_t){true, CP_PAR_EXTRAP, 5};
    cp_enc_preq(&f, 2u, &pq);
    cn_rx(&n, &f);
    CHECK(cp_dec_presp(last_of(CP_FUNC_PRESP), &pr) && pr.result == CP_OK && pr.value == 5);
    pq.value = 21;
    cp_enc_preq(&f, 2u, &pq);
    cn_rx(&n, &f);
    CHECK(cp_dec_presp(last_of(CP_FUNC_PRESP), &pr) && pr.result == CP_ERR_ARG && pr.value == 5);
    /* stream yenidən: 2 ms + 5·2 ms = 12 ms ekstrapolyasiya, 13-cü ms-də TIMEOUT */
    fk.pos = cp_cdeg_to_rad(150);
    stream_frame(&f, 0u, 0, 150, 0, 30u);
    cn_rx(&n, &f);
    CHECK(n.streaming && !(cn_state(&n) & CP_ST_TIMEOUT));
    for (int i = 0; i < 12; i++) {
        cn_tick_1ms(&n);
    }
    CHECK(n.streaming && fk.n_qs == 1);
    cn_tick_1ms(&n);
    CHECK(!n.streaming && fk.n_qs == 2 && (cn_state(&n) & CP_ST_TIMEOUT));

    /* ESTOP OFF -> motor söndürülür; sonra MOVE_TO rədd edilir */
    cp_enc_estop(&f, CP_ESTOP_OFF);
    cn_rx(&n, &f);
    CHECK(!fk.en && fk.n_disable == 1);
    const cp_cmd_t mv = {CP_CMD_MOVE_TO, 0, 1000};
    cp_enc_cmd(&f, 2u, &mv);
    cn_rx(&n, &f);
    CHECK(cp_dec_ack(last_of(CP_FUNC_ACK), &a) && a.op == CP_CMD_MOVE_TO && a.result == CP_ERR_STATE);
}

static void test_master(void)
{
    printf("Master məntiqi\n");
    cm_master_t m;
    cp_frame_t  f;
    n_sent = 0;
    cm_init(&m, 4u, 20u, capture, NULL);

    /* INFO -> oynaq tanınır, stream hədəfi cari mövqedən başlayır */
    cp_info_t i = {CP_DEV_STEPPER, CP_PROTO_VERSION, 0u, 0u, 32700};
    cp_enc_info(&f, 2u, &i);
    cm_rx(&m, &f);
    CHECK(m.j[1].present && m.j[1].target == 32700 && m.j[1].dev_type == CP_DEV_STEPPER);

    /* STATUS sarılmış mövqe +327.67° sərhədini keçir */
    cp_status_t st = {cp_wrap16(32800), 0, 0u, 0u, 0u};
    cp_enc_status(&f, 2u, &st);
    cm_rx(&m, &f);
    CHECK(m.j[1].pos == 32800);

    /* Cavabsız komanda: 10 ms-dən bir təkrar, 4 cəhddən sonra TIMEOUT */
    n_sent = 0;
    const cp_cmd_t en = {CP_CMD_ENABLE, CP_MODE_POSITION, 0};
    CHECK(cm_command(&m, 1u, &en));
    CHECK(!cm_command(&m, 1u, &en)); /* gözləyən var */
    for (int k = 0; k < 45; k++) {
        cm_tick_1ms(&m);
    }
    CHECK(n_sent == 4 && !m.j[0].pend && m.j[0].last_result == CM_RESULT_TIMEOUT);

    /* ACK gəlir -> bitir */
    CHECK(cm_command(&m, 1u, &en));
    const cp_ack_t a = {CP_CMD_ENABLE, CP_OK};
    cp_enc_ack(&f, 1u, &a);
    cm_rx(&m, &f);
    CHECK(!m.j[0].pend && m.j[0].last_result == CP_OK);

    /* Stream: 4 oynaq -> 2 çərçivə, seq artır */
    n_sent = 0;
    m.j[0].target = 100;
    m.j[3].target = -100000;
    cm_send_stream(&m);
    cp_stream_t s;
    CHECK(n_sent == 2);
    CHECK(cp_dec_stream(&sent[0], &s) && sent[0].id == 0x080 && s.pos[0] == 100 && s.seq == 0);
    CHECK(cp_dec_stream(&sent[1], &s) && sent[1].id == 0x081 && s.pos[0] == cp_wrap16(-100000));
    cm_send_stream(&m);
    CHECK(cp_dec_stream(&sent[2], &s) && s.seq == 1);
}

int main(void)
{
    test_unwrap();
    test_codec();
    test_node();
    test_master();
    printf("\n%d keçdi, %d uğursuz\n", n_pass, n_fail);
    return n_fail == 0 ? 0 : 1;
}
