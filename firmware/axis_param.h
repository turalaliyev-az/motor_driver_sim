/*
 * axis_param — oynaq parametrlərinin cədvəl əsaslı oxunması və yazılması (axis_dc.c, axis_stepper.c).
 *
 * Hər float konfiqurasiya sahəsi üçün bir sətir: protokol ID-si, cfg strukturundakı yeri, protokol
 * vahidinin SI qiyməti, icazə verilən diapazon (protokol vahidində) və bayraqlar. Çarpaz şərtlər
 * (i_max ≤ i_trip, pos_min < pos_max ...) cfg-nin surətində yoxlanılır, sonra tətbiq olunur.
 */
#ifndef AXIS_PARAM_H
#define AXIS_PARAM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define AP_OFF    1u /* yazmaq yalnız oynaq söndürülmüş halda                       */
#define AP_REINIT 2u /* yazandan sonra nüvə yenidən qurulur (gainlər, ölçü vahidləri) */
#define AP_ANGLE  4u /* protokol vahidi cdeg (və ya cdeg/s, cdeg/s²)                */

typedef struct {
    uint8_t  id;
    uint8_t  flags;
    uint16_t off;   /* offsetof(cfg, float sahə)            */
    float    unit;  /* bir protokol vahidinin SI qiyməti     */
    int32_t  lo, hi; /* protokol vahidində, daxil olmaqla    */
} ap_float_t;

const ap_float_t *ap_find(const ap_float_t *tab, size_t n, uint8_t id);
int32_t           ap_get(const ap_float_t *p, const void *cfg);
/* Diapazonu yoxlayır və cfg-yə yazır (çarpaz şərtləri çağıran yoxlayır). */
bool              ap_put(const ap_float_t *p, void *cfg, int32_t v);
/* float -> int32, doyma ilə (lroundf-in daşmasının qarşısını alır) */
int32_t           ap_round(float x);

#endif /* AXIS_PARAM_H */
