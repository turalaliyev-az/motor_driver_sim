/*
 * flash_f4 — STM32F4 daxili flash-ın silinməsi/yazılması (RAM-dan icra olunur) və param_store üçün adapter.
 *
 * F407-də flash tək bankdır: silmə/yazma zamanı flash-dan oxumaq CPU-nu dayandırır. Ona görə əməliyyat
 * RAM-dakı funksiyadan, kəsilmələr bağlı halda gedir və gözləmə döngüsündə IWDG yenilənir. Motor bu an
 * mütləq söndürülmüş olmalıdır (node_sys SAVE-i yalnız söndürülmüş oynaqda qəbul edir): 16 KB sektorun
 * silinməsi ~0.25–0.5 s idarəetmə ISR-ini dayandırır.
 */
#ifndef FLASH_F4_H
#define FLASH_F4_H

#include <stdbool.h>
#include <stdint.h>

#include "param_store.h"

bool flash_erase_sector(uint32_t snb);
bool flash_program(uint32_t addr, const uint32_t *src, uint32_t n);
/* Option byte-larda BOR səviyyəsi 3 (2.7 V) deyilsə yaz: qida düşəndə MCU təmiz resetlənsin
 * (flash x32 rejimi də 2.7 V tələb edir). */
bool flash_ensure_bor3(void);

/* sektor 1 və 2 üzərində param_store adapteri */
void flash_store_init(ps_flash_t *fl);

#endif
