#include "as5047.h"

static unsigned popcount16(uint16_t v)
{
    unsigned c = 0u;
    while (v != 0u) {
        v &= (uint16_t)(v - 1u);
        c++;
    }
    return c;
}

uint16_t as5047_cmd_read(uint16_t addr)
{
    uint16_t f = (uint16_t)(0x4000u | (addr & 0x3FFFu));
    if ((popcount16(f) & 1u) != 0u) {
        f |= 0x8000u;
    }
    return f;
}

bool as5047_parity_ok(uint16_t frame)
{
    return (popcount16(frame) & 1u) == 0u;
}

void as5047_init(as5047_t *a, uint16_t diag_div)
{
    *a          = (as5047_t){0};
    a->diag_div = diag_div > 0u ? diag_div : 1u;
    a->diag_cnt = 0u; /* ilk tikdə diaqnostika: LF/maqnit yoxlanılmadan bucağa etibar yoxdur */
}

unsigned as5047_frames(as5047_t *a, uint16_t tx[AS5047_MAX_FRAMES])
{
    if (a->want_errfl) {
        a->kind = 2u;
    } else if (a->diag_cnt == 0u) {
        a->kind = 1u;
    } else {
        a->kind = 0u;
    }
    if (a->kind == 0u) {
        tx[0]   = as5047_cmd_read(AS5047_ANGLECOM);
        tx[1]   = as5047_cmd_read(AS5047_NOP);
        a->n_tx = 2u;
    } else {
        tx[0]   = as5047_cmd_read(a->kind == 1u ? AS5047_DIAAGC : AS5047_ERRFL);
        tx[1]   = as5047_cmd_read(AS5047_ANGLECOM);
        tx[2]   = as5047_cmd_read(AS5047_NOP);
        a->n_tx = 3u;
    }
    return a->n_tx;
}

bool as5047_result(as5047_t *a, const uint16_t rx[AS5047_MAX_FRAMES], bool spi_ok, uint16_t *angle)
{
    const unsigned kind = a->kind;
    if (kind != 2u) {
        a->diag_cnt = (uint16_t)((a->diag_cnt + 1u) % a->diag_div);
    }
    if (!spi_ok) {
        a->n_spi++;
        return false;
    }
    bool ok = true;

    if (kind != 0u) {
        const uint16_t r = rx[1];
        if (!as5047_parity_ok(r)) {
            a->n_parity++;
            ok = false;
            if (kind == 1u) {
                a->diag_cnt = 0u; /* növbəti tikdə yenidən */
            }
        } else if (kind == 1u && (r & AS5047_EF) != 0u) {
            /* (ERRFL oxunuşunun öz cavabında EF gözləniləndir: bayraq ERRFL oxunanda təmizlənir) */
            a->n_ef++;
            a->want_errfl = true;
            ok            = false;
        } else if (kind == 1u) {
            a->last_diag = (uint16_t)(r & 0x3FFFu);
            a->diag_seen = true;
            a->mag_ok    = (r & (AS5047_DIAG_MAGL | AS5047_DIAG_MAGH | AS5047_DIAG_COF)) == 0u &&
                        (r & AS5047_DIAG_LF) != 0u;
            if (!a->mag_ok) {
                a->n_mag++;
            }
        } else {
            a->last_errfl  = (uint16_t)(r & 0x3FFFu);
            a->want_errfl  = false;
        }
    }

    const uint16_t ra = rx[a->n_tx - 1u];
    if (!as5047_parity_ok(ra)) {
        a->n_parity++;
        return false;
    }
    if ((ra & AS5047_EF) != 0u) {
        a->n_ef++;
        a->want_errfl = true; /* ERRFL-i oxu (həm də təmizləyir) */
        return false;
    }
    if (!ok || !a->diag_seen || !a->mag_ok) {
        return false;
    }
    *angle = (uint16_t)(ra & 0x3FFFu);
    return true;
}
