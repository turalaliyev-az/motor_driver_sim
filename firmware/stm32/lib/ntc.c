#include "ntc.h"

#include <math.h>

bool ntc_temp(const ntc_cfg_t *c, uint16_t adc, float *t_c)
{
    const float x = (float)adc / (float)c->adc_full;
    if (x < 0.01f || x > 0.99f) {
        return false;
    }
    const float r   = c->r_pullup * x / (1.0f - x);
    const float t0  = c->t0_c + 273.15f;
    const float inv = 1.0f / t0 + logf(r / c->r0) / c->beta;
    *t_c            = 1.0f / inv - 273.15f;
    return true;
}
