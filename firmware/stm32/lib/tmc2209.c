#include "tmc2209.h"

#include <math.h>

uint8_t tmc_crc8(const uint8_t *d, unsigned n)
{
    uint8_t crc = 0u;
    for (unsigned i = 0u; i < n; i++) {
        uint8_t b = d[i];
        for (unsigned j = 0u; j < 8u; j++) {
            if (((crc >> 7) ^ (b & 0x01u)) != 0u) {
                crc = (uint8_t)((crc << 1) ^ 0x07u);
            } else {
                crc = (uint8_t)(crc << 1);
            }
            b = (uint8_t)(b >> 1);
        }
    }
    return crc;
}

void tmc_write_frame(uint8_t out[8], uint8_t addr, uint8_t reg, uint32_t val)
{
    out[0] = 0x05u;
    out[1] = addr;
    out[2] = (uint8_t)(reg | 0x80u);
    out[3] = (uint8_t)(val >> 24);
    out[4] = (uint8_t)(val >> 16);
    out[5] = (uint8_t)(val >> 8);
    out[6] = (uint8_t)val;
    out[7] = tmc_crc8(out, 7u);
}

void tmc_read_req(uint8_t out[4], uint8_t addr, uint8_t reg)
{
    out[0] = 0x05u;
    out[1] = addr;
    out[2] = (uint8_t)(reg & 0x7Fu);
    out[3] = tmc_crc8(out, 3u);
}

bool tmc_parse_reply(const uint8_t in[8], uint8_t reg, uint32_t *val)
{
    if (in[0] != 0x05u || in[1] != 0xFFu || in[2] != (reg & 0x7Fu) || tmc_crc8(in, 7u) != in[7]) {
        return false;
    }
    *val = ((uint32_t)in[3] << 24) | ((uint32_t)in[4] << 16) | ((uint32_t)in[5] << 8) | (uint32_t)in[6];
    return true;
}

/* I_rms = (CS+1)/32 · V_fs/(R_sense + 0.02 Ω) / √2;  V_fs = 0.325 V (vsense=0), 0.180 V (vsense=1) */
static float irms(uint8_t cs, float vfs, float r)
{
    return ((float)cs + 1.0f) / 32.0f * vfs / (r + 0.02f) * 0.70710678f;
}

float tmc_current(float i_rms, float r_sense, uint8_t *cs, bool *vsense)
{
    /* vsense = 1 daha incə addım verir: CS ≥ 16 alınırsa onu seçirik (dəqiqlik), yoxsa 0 */
    const float vfs_tab[2] = {0.180f, 0.325f};
    for (unsigned k = 0u; k < 2u; k++) {
        const float vfs = vfs_tab[k];
        float       c   = 32.0f * i_rms * 1.41421356f * (r_sense + 0.02f) / vfs - 1.0f;
        if (k == 0u && c > 31.0f) {
            continue; /* vsense=1-in diapazonu çatmır */
        }
        if (c < 0.0f) {
            c = 0.0f;
        }
        if (c > 31.0f) {
            c = 31.0f;
        }
        *cs     = (uint8_t)floorf(c); /* aşağı yuvarlaqla: istənəndən çox cərəyan vermə */
        *vsense = (k == 0u);
        return irms(*cs, vfs, r_sense);
    }
    *cs     = 31u;
    *vsense = false;
    return irms(31u, 0.325f, r_sense);
}

uint8_t tmc_mres(int32_t microsteps)
{
    for (uint8_t m = 0u; m <= 8u; m++) {
        if (microsteps == (256 >> m)) {
            return m;
        }
    }
    return 0xFFu;
}

uint32_t tmc_chopconf(uint8_t mres, bool vsense)
{
    /* datasheet-in reset dəyəri 0x10000053 (intpol=1, HSTRT kodu 5, TOFF=3) + TBL=2 (tövsiyə olunan
     * blanking) + MRES + vsense */
    return 0x10010053u | ((uint32_t)(mres & 0xFu) << 24) | (vsense ? (1u << 17) : 0u);
}

uint32_t tmc_ihold_irun(uint8_t cs_hold, uint8_t cs_run, uint8_t hold_delay)
{
    return ((uint32_t)(cs_hold & 0x1Fu)) | ((uint32_t)(cs_run & 0x1Fu) << 8) | ((uint32_t)(hold_delay & 0xFu) << 16);
}
