#include "axis_param.h"

#include <math.h>
#include <string.h>

#include "canproto.h"

#define CDEG_PER_RAD 5729.5779513f

const ap_float_t *ap_find(const ap_float_t *tab, size_t n, uint8_t id)
{
    for (size_t k = 0u; k < n; k++) {
        if (tab[k].id == id) {
            return &tab[k];
        }
    }
    return NULL;
}

int32_t ap_round(float x)
{
    /* 2147483520 = 2^31-dən kiçik ən böyük float */
    if (!(x < 2147483520.0f)) {
        return (x != x) ? 0 : INT32_MAX; /* NaN -> 0 */
    }
    if (!(x > -2147483520.0f)) {
        return -INT32_MAX;
    }
    return (int32_t)lroundf(x);
}

static float *field(void *cfg, const ap_float_t *p)
{
    return (float *)(void *)((uint8_t *)cfg + p->off);
}

int32_t ap_get(const ap_float_t *p, const void *cfg)
{
    float x;
    memcpy(&x, (const uint8_t *)cfg + p->off, sizeof x);
    return ap_round((p->flags & AP_ANGLE) != 0u ? x * CDEG_PER_RAD : x / p->unit);
}

bool ap_put(const ap_float_t *p, void *cfg, int32_t v)
{
    if (v < p->lo || v > p->hi) {
        return false;
    }
    *field(cfg, p) = ((p->flags & AP_ANGLE) != 0u) ? cp_cdeg_to_rad(v) : (float)v * p->unit;
    return true;
}
