/*
 * can_node — protokolun node (sürücü) tərəfi. Motor növündən asılı deyil:
 * motorla əlaqə cn_axis_t funksiya cədvəli vasitəsilədir (axis_dc.c, axis_stepper.c).
 *
 * Hamısını EYNİ kontekstdən çağırın (məs. idarəetmə ISR-inin 1 kHz addımından):
 *   cn_rx(n, &frame)  — qəbul edilmiş hər çərçivə (CAN RX ISR -> ring buffer -> burada)
 *   cn_tick_1ms(n)    — hər 1 ms, cn_rx-lərdən sonra
 *
 * Stream: master hər T ms-dən bir (STREAM.period) yeni nöqtə göndərir; node iki
 * nöqtə arasını xətti interpolyasiya edir (1 period gecikmə ilə), çərçivə itərsə
 * eyni sürətlə CN_EXTRAP_PERIODS period ekstrapolyasiya edir, sonra özü dayanır.
 */
#ifndef CAN_NODE_H
#define CAN_NODE_H

#include "canproto.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t dev_type; /* CP_DEV_* */
    void   *ctx;

    bool    (*enable)(void *ctx);
    void    (*disable)(void *ctx);
    void    (*stream)(void *ctx, float pos_rad, float vel_rad_s); /* hər 1 ms */
    bool    (*move_to)(void *ctx, float pos_rad);
    void    (*quick_stop)(void *ctx);
    void    (*clear_fault)(void *ctx);
    bool    (*is_enabled)(void *ctx);
    bool    (*is_moving)(void *ctx);
    float   (*position)(void *ctx); /* rad */
    float   (*current)(void *ctx);  /* A   */
    uint8_t (*fault)(void *ctx);    /* 0 = yoxdur */
    bool    (*set_param)(void *ctx, uint8_t id, int32_t value);
    bool    (*get_param)(void *ctx, uint8_t id, int32_t *value);
} cn_axis_t;

typedef void (*cp_send_fn)(void *user, const cp_frame_t *f);

#define CN_EXTRAP_PERIODS     2u /* default; CP_PAR_EXTRAP ilə 1..20 */
#define CN_DEFAULT_STATUS_DIV 2u
#define CN_DEFAULT_MAX_JUMP   200 /* cdeg = 2° */
#define CN_INFO_PERIOD_MS     1000u

typedef struct {
    uint8_t          node_id;
    const cn_axis_t *axis;
    cp_send_fn       send;
    void            *user;

    uint8_t status_div;
    uint8_t extrap_periods;
    int32_t max_jump; /* cdeg */

    bool    streaming;
    bool    have_seq;
    uint8_t last_seq;
    uint8_t flags; /* CP_ST_TIMEOUT | CP_ST_REJECTED (yeni stream və ya CLEAR_FAULT-a qədər) */
    int32_t ref;   /* son açılmış stream hədəfi, cdeg */
    float    seg_start, seg_target, seg_vel, seg_T, sp; /* rad, rad/s, s */
    uint32_t seg_ticks;  /* seqmentin başlanğıcından keçən 1 ms tiklər (tam ədəd: dəqiq müqayisə) */
    uint8_t  seg_period; /* seqmentin müddəti, 0.1 ms (adətən = period; tez gələn çərçivədə uzun) */
    uint8_t  period;     /* stream periodu, 0.1 ms                                               */
    uint32_t ticks_since_frame; /* watchdog                                                       */

    uint32_t ms;
    uint32_t info_next_ms;

    /* statistika */
    uint32_t n_stream, n_dup, n_lost, n_bad, n_timeout, n_rejected;
} cn_node_t;

void    cn_init(cn_node_t *n, uint8_t node_id, const cn_axis_t *axis, cp_send_fn send, void *user);
void    cn_rx(cn_node_t *n, const cp_frame_t *f);
void    cn_tick_1ms(cn_node_t *n);
uint8_t cn_state(const cn_node_t *n);

#ifdef __cplusplus
}
#endif

#endif /* CAN_NODE_H */
