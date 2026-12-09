/*
 * as5047 — AS5047P (14-bit maqnit encoderi, SPI mode 1) üçün saf çərçivə məntiqi və oxuma ardıcıllığı.
 *
 * Çərçivə (16 bit):  komanda  [15] PAR  [14] R/W (1 = oxu)  [13:0] ünvan
 *                    cavab    [15] PAR  [14] EF (əvvəlki çərçivədə xəta)  [13:0] məlumat
 * PAR: bütün 16 bit üzrə cüt paritet. Cavab bir sonrakı çərçivədə gəlir (boru kəməri).
 *
 * Hər 1 ms (mövqe döngüsü) bir "tik":
 *   adi tik:   [READ ANGLECOM, NOP]                → rx[1] = bucaq (gecikməsiz, ~8 µs)
 *   diaq tiki: [READ DIAAGC, READ ANGLECOM, NOP]   → rx[1] = DIAAGC, rx[2] = bucaq  (hər diag_div ms)
 *   xəta tiki: [READ ERRFL,  READ ANGLECOM, NOP]   → rx[1] = ERRFL (oxumaq təmizləyir), rx[2] = bucaq
 * EF: sensor əvvəlki çərçivələrdən birində xəta görüb; ERRFL oxunana qədər hər cavabda qalır.
 * Bucaq etibarsızdır: paritet pozulub, EF qoyulub, maqnit sahəsi diapazondan kənardır (MAGH/MAGL),
 * CORDIC daşıb (COF) və ya ofset kompensasiyası hələ bitməyib (LF = 0).
 */
#ifndef AS5047_H
#define AS5047_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AS5047_NOP      0x0000u
#define AS5047_ERRFL    0x0001u
#define AS5047_DIAAGC   0x3FFCu
#define AS5047_ANGLECOM 0x3FFFu

#define AS5047_EF        (1u << 14)
#define AS5047_DIAG_MAGL (1u << 11)
#define AS5047_DIAG_MAGH (1u << 10)
#define AS5047_DIAG_COF  (1u << 9)
#define AS5047_DIAG_LF   (1u << 8)

#define AS5047_MAX_FRAMES 3u

uint16_t as5047_cmd_read(uint16_t addr); /* paritet daxil */
bool     as5047_parity_ok(uint16_t frame);

typedef struct {
    uint16_t diag_div; /* DIAAGC hər bu qədər tikdə bir (default 100 = 10 Hz) */
    uint16_t diag_cnt;
    bool     want_errfl;
    bool     diag_seen; /* ən azı bir DIAAGC oxunub                            */
    bool     mag_ok;    /* son DIAAGC: sahə normal, CORDIC daşmayıb, LF = 1     */
    uint16_t last_diag, last_errfl;
    unsigned n_tx;      /* bu tikdə göndərilən çərçivə sayı                     */
    uint8_t  kind;      /* 0 adi, 1 diaq, 2 xəta                                */
    /* statistika */
    uint32_t n_parity, n_ef, n_mag, n_spi;
} as5047_t;

void     as5047_init(as5047_t *a, uint16_t diag_div);
/* Bu tikdə göndəriləcək çərçivələr (2 və ya 3) */
unsigned as5047_frames(as5047_t *a, uint16_t tx[AS5047_MAX_FRAMES]);
/* Cavablar (spi_ok = false: SPI vaxtında cavab vermədi). true: *angle etibarlı və təzədir. */
bool     as5047_result(as5047_t *a, const uint16_t rx[AS5047_MAX_FRAMES], bool spi_ok, uint16_t *angle);

#ifdef __cplusplus
}
#endif

#endif /* AS5047_H */
