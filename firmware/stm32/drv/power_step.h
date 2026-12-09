/*
 * power_step — step lövhəsi: TIM8 (STEP impuls paketləri), TIM6 (20 kHz idarəetmə kəsilməsi),
 * ADC1 (Vbus, NTC — proqram triggeri, 1 kHz), TMC2209 pinləri və UART (USART2 yarım-dupleks).
 */
#ifndef POWER_STEP_H
#define POWER_STEP_H

#include <stdbool.h>
#include <stdint.h>

#include "step_plan.h"

void power_step_init(void);          /* EN = 1 (sürücü söndürülü), TIM6 kəsilməsi açıq */
bool step_busy(void);                /* əvvəlki paket hələ bitməyib                     */
void step_launch(const step_burst_t *b);
void step_dir(bool positive);
void step_driver_enable(bool on);    /* EN pini (aktiv aşağı) */
bool step_diag(void);                /* DIAG = 1: sürücü xətası */
void adc_step_start(void);           /* injected [Vbus, NTC] çevrilməsini başlat */
uint16_t adc_step_vbus(void);
uint16_t adc_step_ntc(void);

/* TMC2209 UART (əsas döngü, sorğu ilə; ~1 ms/əməliyyat) */
bool tmc_uart_write(uint8_t reg, uint32_t val);
bool tmc_uart_read(uint8_t reg, uint32_t *val);

#endif
