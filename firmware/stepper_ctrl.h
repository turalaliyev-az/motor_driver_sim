/*
 * stepper_ctrl — step motor üçün portativ idarəetmə nüvəsi.
 *
 * STEP/DIR sürücü çipi (TMC2209, TMC5160, DRV8825 ...) ilə işləyir: çip
 * mikroaddım cərəyanını özü idarə edir, bu nüvə isə hər kəsilmədə motorun
 * hansı mikroaddımda olmalı olduğunu hesablayır. Port faylı fərqi STEP
 * impulsları kimi çıxarır.
 *
 *   sc_isr()                   — 20 kHz, mikroaddım hədəfini qaytarır
 *   sc_output_encoder_update() — (istəyə bağlı) çıxış valındakı absolyut encoder
 *
 * İki rejim:
 *   SC_FB_OPEN — açıq döngü: mövqe = verilən addımlar. Reduktor boşluğunu və
 *                yük altında rotorun geri qalmasını görmür, itən addımı bilmir.
 *   SC_FB_DUAL — çıxış encoderi yavaş düzəliş edir (DC-dəki ikili döngü kimi):
 *                boşluq düzəlir, itən addım "following error" kimi aşkarlanır.
 *   Hər iki rejimdə reduktor boşluğu kompensasiya oluna bilər (backlash.h, cfg.backlash):
 *   OPEN-da sabit təxminlə, DUAL-da öyrənməklə.
 *
 * Vahidlər SI-dir: mövqe çıxış valı üzrə rad.
 */
#ifndef STEPPER_CTRL_H
#define STEPPER_CTRL_H

#include <stdbool.h>
#include <stdint.h>

#include "backlash.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SC_FB_OPEN = 0,
    SC_FB_DUAL = 2,
} sc_feedback_t;

/* motor_ctrl ilə eyni bit mənaları */
#define SC_FAULT_UNDERVOLTAGE (1u << 1) /* platforma (node_sys) qoyur */
#define SC_FAULT_FOLLOWING    (1u << 2)
#define SC_FAULT_OUT_ENCODER  (1u << 3)
#define SC_FAULT_CORR_LIMIT   (1u << 4)
#define SC_FAULT_DRIVER       (1u << 5) /* TMC2209 DIAG / DRV_STATUS / UART əlaqəsi */
#define SC_FAULT_OVERTEMP     (1u << 6)
#define SC_FAULT_OVERVOLTAGE  (1u << 7)

typedef struct {
    float    f_isr_hz; /* sc_isr() tezliyi                          */
    uint32_t pos_div;  /* mövqe addımı = f_isr / pos_div (1 kHz)    */

    int32_t steps_per_rev; /* 200 (1.8°) və ya 400 (0.9°)           */
    int32_t microsteps;    /* sürücüdə qurulan mikroaddım            */
    float   gear_ratio;
    int8_t  dir;           /* +1 / -1                                */

    int32_t out_cpr;  /* çıxış encoderi (yalnız DUAL)              */
    int32_t out_zero;
    int8_t  out_dir;

    float vel_max, acc_max, acc_stop; /* rad/s, rad/s², çıxış        */
    float pos_min, pos_max;           /* rad                          */
    float i_run;                      /* A, sürücüyə yazılır (status)  */

    float following_err_max; /* rad (DUAL) */
    float corr_max;          /* rad (DUAL) */
    float bw_corr_hz;

    float backlash; /* rad, reduktor boşluğunun təxmini; 0 = söndürülüb */
    float bl_learn; /* 0..1, DUAL-da öyrənmə əmsalı                     */

    sc_feedback_t feedback;
} sc_config_t;

typedef struct {
    sc_config_t cfg;

    bool     enabled;
    uint32_t fault;

    float target, sp_pos, sp_vel; /* trayektoriya, rad           */
    float st_pos, st_vel;         /* stream setpoint-i           */
    bool  streaming, stopping;
    float corr;                   /* DUAL düzəlişi, rad          */
    bl_t  bl;                     /* boşluq kompensasiyası       */
    float pos_out;                /* çıxış encoderi, rad         */
    bool  out_valid;

    int32_t ustep; /* sürücünün olmalı olduğu mikroaddım (çıxış)     */

    /* daxili */
    uint32_t tick;
    float    ts_isr, ts_pos, rad_per_ustep, k_corr;
    int32_t  ustep_ref; /* hizalama: bu mikroaddım ...           */
    float    pos_ref;   /* ... bu çıxış mövqeyinə uyğundur        */
    bool     o_init;
    uint16_t o_last_raw;
    int32_t  o_count;
} sc_t;

void sc_default_config(sc_config_t *cfg);
void sc_init(sc_t *s, const sc_config_t *cfg);
/* cfg.backlash / bl_learn dəyişəndən sonra boşluq kompensatorunu yenidən qur (söndürülmüş halda). */
void sc_backlash_setup(sc_t *s);
/* Söndürülmüş halda cfg dəyişəndən sonra (addım/dövr, mikroaddım, reduksiya, istiqamət ...) nüvəni yenidən qurur.
 * Xəta bitləri, açıq döngüdə məlum mövqe (sp_pos) və öyrənilmiş b̂ saxlanılır; ustep sıfırlanır
 * (port söndürülmüş halda öz impuls sayğacını ustep-ə bərabər saxlamalıdır). */
bool sc_reconfigure(sc_t *s);

void sc_enable(sc_t *s);
void sc_disable(sc_t *s);
void sc_clear_faults(sc_t *s);
/* Xarici xəta (SC_FAULT_DRIVER / OVERTEMP / UNDERVOLTAGE ...): bitləri qoyur və söndürür. */
void sc_external_fault(sc_t *s, uint32_t bits);

void sc_set_position(sc_t *s, float pos_rad);
void sc_set_stream(sc_t *s, float pos_rad, float vel_rad_s);
void sc_quick_stop(sc_t *s);

bool    sc_pos_tick_next(const sc_t *s);
void    sc_output_encoder_update(sc_t *s, uint16_t raw, bool valid);
int32_t sc_isr(sc_t *s);

/* DUAL-da çıxış encoderi, OPEN-da verilmiş (komanda) mövqe */
float sc_get_position(const sc_t *s);
bool  sc_is_moving(const sc_t *s);

#ifdef __cplusplus
}
#endif

#endif /* STEPPER_CTRL_H */
