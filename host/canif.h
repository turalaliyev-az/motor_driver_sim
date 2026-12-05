/*
 * canif — PC (Linux) üçün CAN nəqliyyatı. Protokol kodu (canproto, can_master,
 * can_node) bundan xəbərsizdir: yalnız cp_frame_t göndərir və qəbul edir.
 *
 *   "can0", "vcan0", ...   SocketCAN: real USB-CAN adapter və ya virtual CAN
 *   "udp" / "udp:PORT"     127.255.255.255 üzərindən UDP broadcast: vcan qurmaq
 *                          mümkün olmayanda (sudo yoxdur, WSL) eyni maşında test üçün.
 *                          Hər iştirakçı hamının çərçivəsini alır, öz çərçivəsini yox,
 *                          yəni CAN kimi davranır (arbitraj və bit vaxtı istisna).
 */
#ifndef CANIF_H
#define CANIF_H

#include <stddef.h>

#include "canproto.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct canif canif_t;

#define CANIF_UDP_PORT 47100

/* Uğursuz olanda NULL qaytarır və err-ə səbəbi yazır. */
canif_t *canif_open(const char *spec, char *err, size_t errlen);
void     canif_close(canif_t *c);

/* 0 = göndərildi, -1 = xəta (məs. adapterin növbəsi doludur) */
int canif_send(canif_t *c, const cp_frame_t *f);

/* 1 = çərçivə alındı, 0 = timeout_us ərzində heç nə gəlmədi, -1 = xəta.
 * timeout_us = 0: gözləmədən yoxla. */
int canif_recv(canif_t *c, cp_frame_t *f, long timeout_us);

const char *canif_kind(const canif_t *c); /* "socketcan" / "udp" */

#ifdef __cplusplus
}
#endif

#endif /* CANIF_H */
