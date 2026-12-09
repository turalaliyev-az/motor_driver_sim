/*
 * tmc2209 — TMC2209 step sürücüsünün tək xətli UART protokolu (saf hissə: çərçivələr, CRC8, registr dəyərləri).
 *
 * Yazma: [0x05, ünvan, reg | 0x80, d31..d24, d23..d16, d15..d8, d7..d0, CRC]  (8 bayt)
 * Oxuma sorğusu: [0x05, ünvan, reg, CRC]  (4 bayt);  cavab: [0x05, 0xFF, reg, d×4, CRC]  (8 bayt)
 * Ünvan MS1/MS2 pinləri ilə seçilir (UART rejimində onlar mikroaddımı təyin etmir).
 */
#ifndef TMC2209_H
#define TMC2209_H

#include <stdbool.h>
#include <stdint.h>

#define TMC_GCONF      0x00u
#define TMC_GSTAT      0x01u
#define TMC_IFCNT      0x02u
#define TMC_IHOLD_IRUN 0x10u
#define TMC_CHOPCONF   0x6Cu
#define TMC_DRV_STATUS 0x6Fu

/* GCONF: I_scale_analog = 0 (daxili istinad), en_SpreadCycle = 1 (yük altında moment), pdn_disable = 1
 * (PDN_UART pini UART-dır), mstep_reg_select = 1 (mikroaddım CHOPCONF.MRES-dən), multistep_filt = 1 */
#define TMC_GCONF_VALUE ((1u << 2) | (1u << 6) | (1u << 7) | (1u << 8))

/* DRV_STATUS xəta bitləri: ot, s2ga, s2gb, s2vsa, s2vsb (ola/olb — motor yoxdursa da qoyulur, ayrıca) */
#define TMC_DRV_ERR_MASK ((1u << 1) | (1u << 2) | (1u << 3) | (1u << 4) | (1u << 5))
#define TMC_DRV_OTPW     (1u << 0)
#define TMC_DRV_OLA      (1u << 6)
#define TMC_DRV_OLB      (1u << 7)

uint8_t  tmc_crc8(const uint8_t *d, unsigned n);
void     tmc_write_frame(uint8_t out[8], uint8_t addr, uint8_t reg, uint32_t val);
void     tmc_read_req(uint8_t out[4], uint8_t addr, uint8_t reg);
bool     tmc_parse_reply(const uint8_t in[8], uint8_t reg, uint32_t *val);
/* RMS cərəyandan CS (0..31) və vsense; r_sense Ω. Faktiki cərəyanı qaytarır. */
float    tmc_current(float i_rms, float r_sense, uint8_t *cs, bool *vsense);
/* mikroaddım -> MRES (256 -> 0 ... 1 -> 8); etibarsızdırsa 0xFF */
uint8_t  tmc_mres(int32_t microsteps);
uint32_t tmc_chopconf(uint8_t mres, bool vsense);
uint32_t tmc_ihold_irun(uint8_t cs_hold, uint8_t cs_run, uint8_t hold_delay);

#endif
