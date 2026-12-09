/*
 * can_bx — bxCAN1 sürücüsü (registr səviyyəsi): 1 Mbit/s, 16-bit list filtrləri, kəsilmə ilə RX/TX növbələri.
 *
 * Kontekstlər (hər növbədə bir yazan, bir oxuyan — kilidsiz):
 *   RX: CAN1_RX0 ISR (yazır)  -> can_recv() idarəetmə ISR-i (oxuyur)
 *   TX: can_send() idarəetmə ISR-i (yazır) -> CAN1_TX ISR (oxuyur, mailbox-ları yalnız o doldurur)
 * Prioritetlər: idarəetmə ISR 1 > CAN RX 2 > CAN TX/SCE 3 (rəqəm kiçik = yüksək).
 */
#ifndef CAN_BX_H
#define CAN_BX_H

#include <stdbool.h>
#include <stdint.h>

#include "canproto.h"

typedef struct {
    uint32_t rx_drop;   /* proqram növbəsi dolu idi        */
    uint32_t fifo_ovr;  /* aparat FIFO-su daşdı            */
    uint32_t tx_drop;   /* TX növbəsi dolu idi             */
    uint32_t busoff;    /* bus-off hadisələri (ABOM bərpa edir) */
    uint32_t n_rx, n_tx;
} can_stats_t;

/* Səssiz loopback rejimində bir çərçivə göndər/qəbul et: periferiyanın və saatın özünü yoxlaması
 * (bus-a heç nə çıxmır). Normal init-dən əvvəl çağırın. */
bool can_selftest(uint32_t pclk_hz, uint32_t bitrate);
/* ids: qəbul ediləcək 4 standart ID (16-bit list filtri, FIFO0) */
bool can_init(uint32_t pclk_hz, uint32_t bitrate, const uint16_t ids[4]);
bool can_send(const cp_frame_t *f);
bool can_recv(cp_frame_t *f);
void can_get_stats(can_stats_t *s);
uint32_t can_err_word(void); /* TEC | REC << 8 | busoff << 16 */

#endif
