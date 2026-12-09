/* ntc — NTC termistorundan temperatur (Beta tənliyi). NTC GND-yə, R_pullup isə ADC-nin istinad gərginliyinə. */
#ifndef NTC_H
#define NTC_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float    r_pullup; /* Ω                              */
    float    r0;       /* Ω, t0-da                        */
    float    t0_c;     /* °C (adətən 25)                  */
    float    beta;     /* K (məs. 3950)                   */
    uint16_t adc_full; /* 4095                            */
} ntc_cfg_t;

/* false: sensor qısa qapanıb (< 1% FS) və ya qırıqdır (> 99% FS) */
bool ntc_temp(const ntc_cfg_t *c, uint16_t adc, float *t_c);

#endif
