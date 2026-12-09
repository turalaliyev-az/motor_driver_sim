/*
 * enc_spi — AS5047P çıxış encoderi, SPI2 (mode 1, 16 bit, 5.25 MHz), registr səviyyəsində, sorğu ilə.
 * Hər 1 ms idarəetmə ISR-indən: enc_read() 2–3 çərçivə göndərir (~8–12 µs), as5047 ardıcıllığı ilə
 * bucağı, diaqnostikanı (maqnit sahəsi, CORDIC) və xəta bayrağını yoxlayır.
 */
#ifndef ENC_SPI_H
#define ENC_SPI_H

#include <stdbool.h>
#include <stdint.h>

#include "as5047.h"

void enc_init(void);
/* true: *angle (0..16383) etibarlı və təzədir */
bool enc_read(uint16_t *angle);
const as5047_t *enc_state(void);

#endif
