/*
 * periph_calc — STM32F4 periferiyaları üçün saf hesablamalar (registr dəyərləri). Hardware-dən asılı deyil:
 * sim/test_platform.c-də PC-də yoxlanılır, drv/ altındakı sürücülər isə nəticəni registrlərə yazır.
 */
#ifndef PERIPH_CALC_H
#define PERIPH_CALC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- bxCAN bit taymingi ----
 * Bit = 1 (SYNC) + BS1 + BS2 tq; tq = BRP / f_APB1. Nümunə nöqtəsi = (1 + BS1) / (1 + BS1 + BS2).
 * bxCAN: BRP 1..1024, BS1 1..16, BS2 1..8, SJW 1..4. */
typedef struct {
    uint16_t brp;
    uint8_t  bs1, bs2, sjw;
    uint8_t  ntq;         /* tq / bit                    */
    uint16_t sp_permille; /* nümunə nöqtəsi, ‰           */
} bxcan_timing_t;

/* Bitrate dəqiq alınmalıdır (qalıqsız bölünmə); nümunə nöqtəsi hədəfə ən yaxın olanı seçilir. */
bool     bxcan_timing(uint32_t pclk_hz, uint32_t bitrate, uint16_t sp_target_permille, bxcan_timing_t *t);
uint32_t bxcan_btr(const bxcan_timing_t *t); /* CAN_BTR (LBKM/SILM-siz) */
/* 16-bit "list" rejimində bir filtr elementi: STID[10:0] << 5, RTR = 0, IDE = 0 */
static inline uint16_t bxcan_filter16(uint16_t std_id) { return (uint16_t)((std_id & 0x7FFu) << 5); }
/* TX mailbox-un TIR registri (TXRQ-suz): STID << 21 */
static inline uint32_t bxcan_tir(uint16_t std_id) { return ((uint32_t)std_id & 0x7FFu) << 21; }

/* ---- USART ---- (OVER8 = 0): BRR = round(f_pclk / baud) */
uint16_t usart_brr(uint32_t pclk_hz, uint32_t baud);

/* ---- ADC injected ardıcıllığı ----
 * F4-ün xüsusiyyəti: JL = n-1 olanda çevrilmə JSQ(5-n)..JSQ4 ilə gedir, nəticələr JDR1..JDRn-ə düşür.
 * ch[0] birinci çevrilir (cərəyan: PWM triggerinə ən yaxın an). */
uint32_t adc_jsqr(const uint8_t *ch, unsigned n);
/* SMPRx: kanal ch üçün nümunə müddəti kodu (0..7) — registr və bit sürüşməsi */
static inline uint32_t adc_smpr_shift(uint8_t ch) { return 3u * (uint32_t)(ch % 10u); }

#ifdef __cplusplus
}
#endif

#endif /* PERIPH_CALC_H */
