/*
 * power_dc — DC lövhəsinin güc hissəsi: TIM1 (H-körpü PWM + dead-time + BKIN), ADC1 (TIM1 ilə sinxron
 * injected ölçmələr) və TIM3 (motor encoderi, ×4).
 *
 * TIM1 mərkəzə uyğun (center-aligned 1), ARR = 4199 -> 20 kHz, RCR = 1: update hər periodda bir dəfə,
 * sayğacın ZİRVƏSİNDƏ (RCR sayğac işə düşməzdən əvvəl yazılır). Zirvədə hər iki yarım-körpünün aşağı
 * açarı açıqdır (sıfır gərginlik halı), keçid səs-küyü ən uzaqdadır və bu an cərəyanın orta qiymətidir.
 * TRGO = update -> ADC1 injected ardıcıllığı: [cərəyan, Vbus, NTC] -> JEOC kəsilməsi = idarəetmə ISR-i.
 *
 * Qoruma aparatdadır: BKIN (gate driver-in nFAULT-u, aktiv aşağı) MOE-ni proqramdan asılı olmadan
 * söndürür; OSSI = 1 olduğu üçün çıxışlar söndürülmüş halda aktiv şəkildə "bütün açarlar bağlı"
 * səviyyəsində saxlanılır. Debugger CPU-nu dayandıranda TIM1 də dayanır və çıxışlar söndürülür.
 */
#ifndef POWER_DC_H
#define POWER_DC_H

#include <stdbool.h>
#include <stdint.h>

void power_dc_init(void);  /* TIM1 işləyir (ADC triggeri), körpü söndürülü, ADC kəsilməsi açıq */
void bridge_set(float duty); /* duty ∈ [-1, 1]; MOE yalnız BKIN aktiv deyilsə qoyulur */
void bridge_off(void);
bool bridge_brk_latched(void); /* BKIN hadisəsi olub (bridge_brk_clear-ə qədər)  */
bool bridge_brk_active(void);  /* BKIN pini hazırda aktivdir                     */
void bridge_brk_clear(void);   /* pin aktiv deyilsə latch-ı təmizlə               */

static inline uint16_t adc_i_raw(void);
static inline uint16_t adc_vbus_raw(void);
static inline uint16_t adc_ntc_raw(void);
static inline uint16_t enc_motor_raw(void);
static inline bool     adc_jeoc_pending(void);
static inline void     adc_jeoc_clear(void);

#include "stm32f4xx.h"
static inline uint16_t adc_i_raw(void) { return (uint16_t)ADC1->JDR1; }
static inline uint16_t adc_vbus_raw(void) { return (uint16_t)ADC1->JDR2; }
static inline uint16_t adc_ntc_raw(void) { return (uint16_t)ADC1->JDR3; }
static inline uint16_t enc_motor_raw(void) { return (uint16_t)TIM3->CNT; }
static inline bool     adc_jeoc_pending(void) { return (ADC1->SR & ADC_SR_JEOC) != 0u; }
static inline void     adc_jeoc_clear(void) { ADC1->SR = ~ADC_SR_JEOC; }

#endif
