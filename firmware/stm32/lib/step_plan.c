#include "step_plan.h"

uint16_t step_plan(uint32_t delta_abs, uint32_t window, uint32_t min_period, uint32_t min_high, step_burst_t *b)
{
    const uint32_t usable = (window * 9u) / 10u;
    if (delta_abs == 0u || min_period < 2u || usable < min_period) {
        b->n = 0u;
        return 0u;
    }
    uint32_t n = delta_abs;
    if (n > STEP_PLAN_MAX_RCR) {
        n = STEP_PLAN_MAX_RCR;
    }
    if (n > usable / min_period) {
        n = usable / min_period;
    }
    uint32_t period = usable / n;
    if (period > 65536u) {
        period = 65536u;
    }
    uint32_t high = period / 2u;
    if (high < min_high) {
        high = min_high;
    }
    if (high > period - 1u) {
        high = period - 1u;
    }
    b->arr = (uint16_t)(period - 1u);
    b->ccr = (uint16_t)(period - high);
    b->rcr = (uint8_t)(n - 1u);
    b->n   = (uint16_t)n;
    return (uint16_t)n;
}
