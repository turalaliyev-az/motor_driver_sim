#include "param_store.h"

#include <stddef.h>

#define ERASED 0xFFFFFFFFu

/* CRC-32 (IEEE 802.3, əks bit ardıcıllığı), 16 elementli cədvəl: bayta 2 baxış */
static const uint32_t CRC_NIB[16] = {
    0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu, 0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
    0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu, 0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu,
};

uint32_t ps_crc32(uint32_t crc, const void *data, uint32_t len)
{
    const uint8_t *p = data;
    crc              = ~crc;
    for (uint32_t k = 0u; k < len; k++) {
        crc ^= p[k];
        crc = (crc >> 4) ^ CRC_NIB[crc & 0xFu];
        crc = (crc >> 4) ^ CRC_NIB[crc & 0xFu];
    }
    return ~crc;
}

static uint32_t rec_crc(uint32_t seq, uint32_t lenw, const uint32_t *data, uint32_t n)
{
    uint32_t c = ps_crc32(0u, &seq, 4u);
    c          = ps_crc32(c, &lenw, 4u);
    return ps_crc32(c, data, 4u * n);
}

static uint32_t len_word(uint32_t n)
{
    return (n & 0xFFFFu) | ((~n & 0xFFFFu) << 16);
}

static bool blank(const ps_flash_t *fl, unsigned s, uint32_t off, uint32_t n)
{
    if (off + n > fl->words) {
        return false;
    }
    for (uint32_t k = 0u; k < n; k++) {
        if (fl->base[s][off + k] != ERASED) {
            return false;
        }
    }
    return true;
}

/* Sektoru başdan oxu: ən yeni etibarlı qeydi ps-ə təklif et, quyruğu qaytar. */
static uint32_t scan(ps_t *ps, unsigned s)
{
    const ps_flash_t *fl  = ps->fl;
    const uint32_t   *w   = fl->base[s];
    uint32_t          off = 0u;

    while (off + PS_HDR_WORDS + 1u <= fl->words) {
        if (w[off] == ERASED) {
            /* quyruq: qalan hissə boş olmalıdır (əks halda yarımçıq proqramlanmış söz var) */
            return blank(fl, s, off, fl->words - off) ? off : PS_TAIL_BAD;
        }
        if (w[off] != PS_MAGIC) {
            return PS_TAIL_BAD;
        }
        const uint32_t lenw = w[off + 2u];
        const uint32_t n    = lenw & 0xFFFFu;
        if (lenw != len_word(n) || n > PS_MAX_WORDS || off + PS_HDR_WORDS + n + 1u > fl->words) {
            return PS_TAIL_BAD; /* başlıq yarımçıqdır: qeydin sonu bilinmir */
        }
        const uint32_t seq = w[off + 1u];
        if (w[off + PS_HDR_WORDS + n] == PS_COMMIT &&
            rec_crc(seq, lenw, &w[off + PS_HDR_WORDS], n) == w[off + 3u] && seq != 0u && seq != ERASED) {
            if (!ps->have || (int32_t)(seq - ps->seq) > 0) {
                ps->have    = true;
                ps->seq     = seq;
                ps->active  = s;
                ps->rec_off = off;
                ps->rec_len = n;
            }
        } else {
            ps->n_bad++;
        }
        off += PS_HDR_WORDS + n + 1u;
    }
    return (off <= fl->words && blank(fl, s, off, fl->words - off)) ? off : PS_TAIL_BAD;
}

bool ps_open(ps_t *ps, const ps_flash_t *fl)
{
    ps->fl      = fl;
    ps->have    = false;
    ps->active  = 0u;
    ps->rec_off = 0u;
    ps->rec_len = 0u;
    ps->seq     = 0u;
    ps->n_bad   = 0u;
    ps->n_erase = 0u;
    ps->n_write = 0u;
    ps->tail[0] = scan(ps, 0u);
    ps->tail[1] = scan(ps, 1u);
    return ps->have;
}

const uint32_t *ps_data(const ps_t *ps, uint32_t *n_words)
{
    if (!ps->have) {
        *n_words = 0u;
        return NULL;
    }
    *n_words = ps->rec_len;
    return &ps->fl->base[ps->active][ps->rec_off + PS_HDR_WORDS];
}

static bool write_at(ps_t *ps, unsigned s, uint32_t off, const uint32_t *data, uint32_t n, uint32_t seq)
{
    const ps_flash_t *fl     = ps->fl;
    const uint32_t    lenw   = len_word(n);
    const uint32_t    hdr[4] = {PS_MAGIC, seq, lenw, rec_crc(seq, lenw, data, n)};
    const uint32_t    commit = PS_COMMIT;

    ps->n_write++;
    ps->tail[s] = PS_TAIL_BAD; /* yazı bitənə qədər bu sektorun quyruğuna etibar yoxdur */
    if (!fl->program(fl->user, s, off, hdr, PS_HDR_WORDS) ||
        (n > 0u && !fl->program(fl->user, s, off + PS_HDR_WORDS, data, n)) ||
        !fl->program(fl->user, s, off + PS_HDR_WORDS + n, &commit, 1u)) {
        return false;
    }
    /* geri oxu: yazılanı flash-dan yoxla */
    const uint32_t *w = &fl->base[s][off];
    if (w[0] != PS_MAGIC || w[1] != seq || w[2] != lenw || w[PS_HDR_WORDS + n] != PS_COMMIT ||
        rec_crc(seq, lenw, &w[PS_HDR_WORDS], n) != hdr[3]) {
        return false;
    }
    ps->have    = true;
    ps->seq     = seq;
    ps->active  = s;
    ps->rec_off = off;
    ps->rec_len = n;
    ps->tail[s] = off + PS_HDR_WORDS + n + 1u;
    return true;
}

bool ps_save(ps_t *ps, const uint32_t *data, uint32_t n_words)
{
    const ps_flash_t *fl   = ps->fl;
    const uint32_t    need = PS_HDR_WORDS + n_words + 1u;
    uint32_t          seq  = ps->seq + 1u;
    if (seq == 0u || seq == ERASED) {
        seq = 1u;
    }
    if (n_words > PS_MAX_WORDS || need > fl->words) {
        return false;
    }

    /* 1) aktiv sektorun sonuna */
    const unsigned a = ps->active;
    const uint32_t t = ps->tail[a];
    if (t != PS_TAIL_BAD && t + need <= fl->words && blank(fl, a, t, need)) {
        return write_at(ps, a, t, data, n_words, seq);
    }
    /* 2) o biri sektorun əvvəlinə (lazım olsa silməklə) */
    const unsigned b = 1u - a;
    if (!blank(fl, b, 0u, fl->words)) {
        ps->n_erase++;
        ps->tail[b] = PS_TAIL_BAD;
        if (!fl->erase(fl->user, b) || !blank(fl, b, 0u, fl->words)) {
            return false;
        }
        ps->tail[b] = 0u;
    }
    return write_at(ps, b, 0u, data, n_words, seq);
}

bool ps_prepare_spare(ps_t *ps)
{
    const ps_flash_t *fl = ps->fl;
    const unsigned    b  = 1u - ps->active;
    if (!ps->have) {
        /* qeyd yoxdur: hər iki sektor təmiz olsun ki, ilk SAVE silmə gözləməsin */
        for (unsigned s = 0u; s < 2u; s++) {
            if (!blank(fl, s, 0u, fl->words)) {
                ps->n_erase++;
                if (!fl->erase(fl->user, s) || !blank(fl, s, 0u, fl->words)) {
                    return false;
                }
            }
            ps->tail[s] = 0u;
        }
        return true;
    }
    if (blank(fl, b, 0u, fl->words)) {
        ps->tail[b] = 0u;
        return true;
    }
    ps->n_erase++;
    if (!fl->erase(fl->user, b) || !blank(fl, b, 0u, fl->words)) {
        ps->tail[b] = PS_TAIL_BAD;
        return false;
    }
    ps->tail[b] = 0u;
    return true;
}
