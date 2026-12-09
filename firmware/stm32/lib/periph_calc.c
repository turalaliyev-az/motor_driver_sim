#include "periph_calc.h"

bool bxcan_timing(uint32_t pclk_hz, uint32_t bitrate, uint16_t sp_target_permille, bxcan_timing_t *t)
{
    bool     found     = false;
    uint32_t best_err  = 0xFFFFFFFFu;
    uint32_t best_ntq  = 0u;

    if (bitrate == 0u) {
        return false;
    }
    for (uint32_t brp = 1u; brp <= 1024u; brp++) {
        const uint64_t den = (uint64_t)brp * bitrate;
        if (den > pclk_hz || (pclk_hz % den) != 0u) {
            continue;
        }
        const uint32_t ntq = (uint32_t)(pclk_hz / den);
        if (ntq < 8u || ntq > 25u) {
            continue;
        }
        for (uint32_t bs2 = 1u; bs2 <= 8u; bs2++) {
            if (ntq < bs2 + 2u) {
                continue;
            }
            const uint32_t bs1 = ntq - 1u - bs2;
            if (bs1 < 1u || bs1 > 16u) {
                continue;
            }
            const uint32_t sp  = (1000u * (1u + bs1) + ntq / 2u) / ntq;
            const uint32_t err = (sp > sp_target_permille) ? sp - sp_target_permille : sp_target_permille - sp;
            /* bərabərlikdə daha çox tq (daha incə SJW/faza ayarı) */
            if (err < best_err || (err == best_err && ntq > best_ntq)) {
                best_err       = err;
                best_ntq       = ntq;
                t->brp         = (uint16_t)brp;
                t->bs1         = (uint8_t)bs1;
                t->bs2         = (uint8_t)bs2;
                t->sjw         = (uint8_t)(bs2 < 4u ? bs2 : 4u);
                t->ntq         = (uint8_t)ntq;
                t->sp_permille = (uint16_t)sp;
                found          = true;
            }
        }
    }
    return found;
}

uint32_t bxcan_btr(const bxcan_timing_t *t)
{
    return ((uint32_t)(t->sjw - 1u) << 24) | ((uint32_t)(t->bs2 - 1u) << 20) | ((uint32_t)(t->bs1 - 1u) << 16) |
           (uint32_t)(t->brp - 1u);
}

uint16_t usart_brr(uint32_t pclk_hz, uint32_t baud)
{
    return (uint16_t)((pclk_hz + baud / 2u) / baud);
}

uint32_t adc_jsqr(const uint8_t *ch, unsigned n)
{
    if (n < 1u || n > 4u) {
        return 0u;
    }
    uint32_t v = (uint32_t)(n - 1u) << 20;
    for (unsigned k = 0u; k < n; k++) {
        v |= ((uint32_t)ch[k] & 0x1Fu) << (5u * (k + 4u - n));
    }
    return v;
}
