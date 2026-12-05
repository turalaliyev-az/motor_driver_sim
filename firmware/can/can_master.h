/*
 * can_master — protokolun master tərəfi (ESP32-S3 və ya PC). Portativ C.
 *
 *   cm_rx()          — qəbul edilən hər çərçivə
 *   cm_tick_1ms()    — hər 1 ms (ACK gözləyən sorğuların təkrarı)
 *   cm_send_stream() — hər stream periodunda; əvvəl j[].target-ləri yeniləyin
 *
 * Oynaq indeksi = node ID - 1.
 */
#ifndef CAN_MASTER_H
#define CAN_MASTER_H

#include "can_node.h" /* cp_send_fn */
#include "canproto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CM_MAX_JOINTS     12u
#define CM_RETRY_MS       10u
#define CM_MAX_TRIES      4u
#define CM_RESULT_PENDING 0xFEu
#define CM_RESULT_TIMEOUT 0xFFu

typedef struct {
    bool     present;
    uint8_t  dev_type, state, fault;
    int32_t  pos;        /* cdeg, son ölçülən (açılmış, tam) */
    int16_t  current_ma;
    uint8_t  status_seq;
    uint32_t last_rx_ms;

    int32_t target; /* cdeg — növbəti STREAM-də göndəriləcək */

    /* ACK gözləyən sorğu (hər oynaq üçün bir dənə) */
    bool       pend;
    cp_frame_t pend_frame;
    uint8_t    pend_func; /* CP_FUNC_CMD / CP_FUNC_PREQ */
    uint8_t    pend_key;  /* op / param                 */
    uint8_t    pend_tries;
    uint32_t   pend_deadline;
    uint8_t    last_result; /* CP_OK ... / CM_RESULT_*   */
    int32_t    last_value;

    uint32_t n_status, n_retry, n_timeout;
} cm_joint_t;

typedef struct {
    cm_joint_t j[CM_MAX_JOINTS];
    uint8_t    n_joints;
    uint8_t    seq;
    uint8_t    period; /* 0.1 ms */
    uint32_t   ms;
    cp_send_fn send;
    void      *user;
    uint32_t   n_bad;
} cm_master_t;

void cm_init(cm_master_t *m, uint8_t n_joints, uint8_t period_100us, cp_send_fn send, void *user);
void cm_rx(cm_master_t *m, const cp_frame_t *f);
void cm_tick_1ms(cm_master_t *m);
void cm_send_stream(cm_master_t *m);

/* ACK gözləyən sorğular. Oynaqda başqa sorğu gözləyirsə false (sonra yenidən cəhd edin).
 * Nəticə: j[].last_result (CM_RESULT_PENDING bitənə qədər). Təkrarlar avtomatikdir;
 * bütün komandalar idempotentdir, ona görə təkrar göndərmə təhlükəsizdir. */
bool cm_command(cm_master_t *m, uint8_t node, const cp_cmd_t *c);
bool cm_param(cm_master_t *m, uint8_t node, bool write, uint8_t param, int32_t value);
bool cm_busy(const cm_master_t *m, uint8_t node);

void cm_estop(cm_master_t *m, uint8_t mode);

static inline cm_joint_t *cm_joint(cm_master_t *m, uint8_t node)
{
    return &m->j[node - 1u];
}

#ifdef __cplusplus
}
#endif

#endif /* CAN_MASTER_H */
