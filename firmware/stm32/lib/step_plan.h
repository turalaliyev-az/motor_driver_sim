/*
 * step_plan — 50 µs-lik pəncərədə n STEP impulsunu TIM8-in bir "burst"u kimi planlaşdırır (saf hesablama).
 *
 * TIM8: PWM mode 2 (CNT < CCR: aşağı, CNT ≥ CCR: yuxarı), one-pulse rejimi, RCR = n-1:
 * taymer n period sayır və özü dayanır. Period = ARR+1, impulsun yuxarı hissəsi = ARR+1-CCR,
 * ilk yüksələn kənar CCR tikdən sonra (DIR-in qurulma vaxtı: TMC2209 tDSU = 20 ns).
 * Burst pəncərənin ≤ 90%-ində bitir ki, növbəti ISR-də taymer boş olsun.
 */
#ifndef STEP_PLAN_H
#define STEP_PLAN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define STEP_PLAN_MAX_RCR 256u /* TIM8 RCR 8-bit */

typedef struct {
    uint16_t arr, ccr;
    uint8_t  rcr; /* n - 1 */
    uint16_t n;
} step_burst_t;

/* |delta| addımdan bu pəncərədə nə qədərini çıxarmaq olar; 0 = heç nə. Qalanı növbəti pəncərəyə qalır.
 * window: pəncərə, taymer tiki; min_period / min_high: sürücünün limitləri, tik. */
uint16_t step_plan(uint32_t delta_abs, uint32_t window, uint32_t min_period, uint32_t min_high, step_burst_t *b);

#ifdef __cplusplus
}
#endif

#endif /* STEP_PLAN_H */
