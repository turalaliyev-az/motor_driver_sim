/*
 * param_store — flash-da parametrlər üçün log strukturlu A/B saxlama (portativ, hardware-dən asılı deyil).
 *
 * İki sektor (STM32F407: sektor 1 və 2, hər biri 16 KB). Hər SAVE aktiv sektorun sonuna yeni qeyd əlavə
 * edir; köhnələr silinmir. Ən böyük seq-li etibarlı qeyd cari parametrlərdir. Sektor dolanda qeyd o biri
 * sektorun əvvəlinə yazılır (o, açılışda ps_prepare_spare() ilə əvvəlcədən silinir, ona görə işləyərkən
 * silmə demək olar ki, lazım olmur).
 *
 * Qeyd (32-bit sözlər, ardıcıl proqramlanır):
 *
 *     [0] PS_MAGIC          — "slot tutuldu"
 *     [1] seq               — monoton artır
 *     [2] len | ~len << 16  — faydalı yük sözlərinin sayı, öz-özünü yoxlayan
 *     [3] crc32(seq, [2], yük)
 *     [4 .. 4+len)  yük
 *     [4+len] PS_COMMIT     — sonuncu yazılır: bu söz yoxdursa qeyd yarımçıqdır
 *
 * Qida yazının istənilən anında kəsilsə: yarımçıq qeyd CRC/COMMIT ilə rədd edilir və əvvəlki etibarlı
 * qeyd qüvvədə qalır. Başlıq yarımçıqdırsa (len oxunmur), sektorun "quyruğu" etibarsız sayılır və növbəti
 * yazı o biri sektora gedir. Bütün bunlar sim/test_platform.c-də yazının hər sözündə qidanın kəsilməsi
 * ilə yoxlanılır.
 */
#ifndef PARAM_STORE_H
#define PARAM_STORE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PS_MAGIC     0x50415231u /* "PAR1" */
#define PS_COMMIT    0xC0331770u
#define PS_HDR_WORDS 4u
#define PS_MAX_WORDS 256u /* bir qeydin faydalı yükü, söz */
#define PS_TAIL_BAD  0xFFFFFFFFu

/* Flash əməliyyatları (port verir). Oxumaq yaddaşa xəritələnmiş ünvandan birbaşa olur. */
typedef struct {
    void           *user;
    const uint32_t *base[2]; /* sektorların başlanğıcı (oxumaq üçün)          */
    uint32_t        words;   /* sektorun ölçüsü, 32-bit söz                   */
    bool (*erase)(void *user, unsigned sector);
    /* n sözü sector-un word_off ünvanından başlayaraq proqramla (ardıcıl, aşağıdan yuxarı) */
    bool (*program)(void *user, unsigned sector, uint32_t word_off, const uint32_t *src, uint32_t n);
} ps_flash_t;

typedef struct {
    const ps_flash_t *fl;
    bool     have;     /* etibarlı qeyd var                             */
    unsigned active;   /* ən yeni qeydin sektoru                        */
    uint32_t rec_off;  /* ən yeni qeydin söz ofseti                     */
    uint32_t rec_len;  /* onun faydalı yükü, söz                         */
    uint32_t seq;      /* onun seq-i (0 = qeyd yoxdur)                  */
    uint32_t tail[2];  /* hər sektorun növbəti boş sözü (PS_TAIL_BAD = istifadə olunmaz) */
    /* statistika */
    uint32_t n_bad;    /* açılışda rədd edilmiş (yarımçıq/pozulmuş) qeydlər */
    uint32_t n_erase, n_write;
} ps_t;

uint32_t ps_crc32(uint32_t crc, const void *data, uint32_t len); /* CRC-32 (IEEE), crc=0 ilə başlayın */

/* Hər iki sektoru oxuyub ən yeni etibarlı qeydi tapır. Qeyd yoxdursa false. */
bool ps_open(ps_t *ps, const ps_flash_t *fl);
/* Ən yeni qeydin faydalı yükü (yaddaşa xəritələnmiş, birbaşa flash-dan). */
const uint32_t *ps_data(const ps_t *ps, uint32_t *n_words);
/* Yeni qeyd yaz. Uğursuz olsa əvvəlki qeyd qüvvədə qalır. */
bool ps_save(ps_t *ps, const uint32_t *data, uint32_t n_words);
/* Aktiv olmayan sektor boş deyilsə sil (açılışda, motor işləməzdən əvvəl). */
bool ps_prepare_spare(ps_t *ps);

#ifdef __cplusplus
}
#endif

#endif /* PARAM_STORE_H */
