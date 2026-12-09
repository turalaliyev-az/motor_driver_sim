/*
 * motor_ctrl — fırçalı DC motor üçün portativ kaskad idarəetmə nüvəsi.
 *
 * Bu modul heç bir hardware-dən asılı deyil: eyni kod PC simulyasiyasında
 * (sim/) və STM32 / ESP32 üzərində dəyişmədən işləyir. Hardware ilə bütün
 * əlaqə iki funksiya vasitəsilədir:
 *
 *     mc_output_encoder_update()  — çıxış (absolyut) encoderin yeni dəyəri
 *     mc_isr()                    — PWM ilə sinxron kəsilmədə (20 kHz) çağırılır,
 *                                   ölçmələri alır və H-körpü üçün duty qaytarır
 *
 * Döngülər (hamısı mc_isr() içində, öz bölücüləri ilə):
 *
 *     mövqe P + sürət feedforward  (f_isr / pos_div,  default 1 kHz)
 *       + boşluq kompensasiyası (backlash.h): istiqamətdən asılı ofset, ikili döngüdə öyrənilir
 *       └─ sürət PI                (f_isr / vel_div,  default 5 kHz)
 *            └─ cərəyan PI + əks-EMF feedforward      (f_isr, default 20 kHz)
 *
 * Bütün hesablamalar float (single precision) ilədir: Cortex-M4F FPU-su
 * double-u dəstəkləmir, double orada proqramla emulyasiya olunur və çox yavaşdır.
 *
 * Vahidlər SI-dir. Mövqe və sürət ÇIXIŞ valı üzrə rad və rad/s-dir
 * (adında "motor" olanlar istisna).
 */
#ifndef MOTOR_CTRL_H
#define MOTOR_CTRL_H

#include <stdbool.h>
#include <stdint.h>

#include "backlash.h"
#include "mc_ident.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MC_FB_MOTOR  = 0, /* mövqe yalnız motor encoderindən — reduktor boşluğunu görmür      */
    MC_FB_OUTPUT = 1, /* mövqe yalnız çıxış encoderindən — boşluq varsa yellənir!         */
    MC_FB_DUAL   = 2, /* sərt döngü motor encoderində, çıxış encoderi yavaş düzəliş edir   */
} mc_feedback_t;

typedef enum {
    MC_MODE_DISABLED = 0,
    MC_MODE_CURRENT  = 1, /* moment (cərəyan) rejimi */
    MC_MODE_VELOCITY = 2,
    MC_MODE_POSITION = 3,
    MC_MODE_IDENT    = 4, /* parametrlərin identifikasiyası (mc_ident.h): körpüyə gərginlik birbaşa */
} mc_mode_t;

#define MC_FAULT_OVERCURRENT  (1u << 0) /* |i| > i_trip                                    */
#define MC_FAULT_UNDERVOLTAGE (1u << 1) /* vbus < vbus_min                                 */
#define MC_FAULT_FOLLOWING    (1u << 2) /* mövqe xətası > following_err_max                */
#define MC_FAULT_OUT_ENCODER  (1u << 3) /* çıxış encoderi etibarsızdır                     */
#define MC_FAULT_CORR_LIMIT   (1u << 4) /* dual düzəliş limitə çatdı: encoder istiqaməti?  */
/* Platformanın (node_sys / port) xarici xətaları: mc_external_fault() ilə qoyulur */
#define MC_FAULT_DRIVER       (1u << 5) /* gate driver / BKIN / sürücü çipi xətası          */
#define MC_FAULT_OVERTEMP     (1u << 6) /* temperatur həddi və ya sensor qırıqdır          */
#define MC_FAULT_OVERVOLTAGE  (1u << 7) /* vbus > vbus_max (rekuperasiya, qida xətası)     */

typedef struct {
    /* --- döngü tezlikləri --- */
    float    f_isr_hz; /* mc_isr() çağırış tezliyi = cərəyan döngüsü, Hz            */
    uint32_t vel_div;  /* sürət döngüsü = f_isr / vel_div                            */
    uint32_t pos_div;  /* mövqe döngüsü = f_isr / pos_div (vel_div-ə bölünməlidir)   */

    /* --- motor və mexanika --- */
    float   R;          /* Ω, sarğı müqaviməti                                       */
    float   L;          /* H, sarğı induktivliyi                                     */
    float   Kt;         /* Nm/A (= Ke, V·s/rad)                                      */
    float   J_motor;    /* kg·m², rotor ətaləti                                      */
    float   J_load;     /* kg·m², yük ətaləti (çıxış tərəfdə)                        */
    float   gear_ratio; /* motor dövrü / çıxış dövrü                                 */
    int32_t motor_cpr;  /* motor encoderi, count/dövr (quadrature 4x-dən sonra)      */
    int32_t out_cpr;    /* çıxış encoderi, count/dövr (14-bit = 16384)               */
    int32_t out_zero;   /* çıxış encoderinin 0° nöqtəsi, count [0, out_cpr)          */
    int8_t  motor_dir;  /* +1 / -1                                                   */
    int8_t  out_dir;    /* +1 / -1                                                   */

    /* --- limitlər --- */
    float i_max;             /* A, cərəyan istinadının limiti                        */
    float i_trip;            /* A, ölçülən cərəyan bunu keçsə dərhal söndür          */
    float duty_max;          /* 0..1 (bootstrap üçün 1-dən kiçik)                    */
    float vbus_min;          /* V                                                    */
    float vbus_max;          /* V, bunu keçsə dərhal söndür (0 = yoxlama yoxdur)     */
    float vel_max;           /* rad/s, çıxış (MOVE_TO üçün)                          */
    float acc_max;           /* rad/s², çıxış                                        */
    float acc_stop;          /* rad/s², sürətli dayanma (quick stop) təcili          */
    float pos_min, pos_max;  /* rad, oynağın icazə verilən diapazonu                 */
    float following_err_max; /* rad                                                  */
    float corr_max;          /* rad, dual düzəlişin maksimumu                        */

    /* --- döngü bandwidth-ləri: gainlər bunlardan hesablanır --- */
    float bw_current_hz;
    float bw_velocity_hz;
    float bw_observer_hz;
    float bw_position_hz;
    float bw_corr_hz;

    /* --- reduktor boşluğunun kompensasiyası (MOTOR və DUAL rejimlərində) --- */
    float backlash; /* rad, boşluğun təxmini; 0 = söndürülüb                       */
    float bl_learn; /* 0..1, DUAL-da öyrənmə əmsalı (0 = sabit təxmin)             */

    mc_feedback_t feedback;
} mc_config_t;

typedef struct {
    mc_config_t cfg;

    /* gainlər — mc_compute_gains() doldurur; işləyərkən dəyişmək olar */
    float kp_i, ki_i; /* cərəyan PI:  V/A, V/(A·s)                       */
    float kp_v, ki_v; /* sürət PI:    A/(rad/s), A/rad (motor valı)      */
    float kp_o, ki_o; /* sürət müşahidəçisi (PLL)                        */
    float kp_p;       /* mövqe P:     1/s                                */
    float k_corr;     /* dual düzəliş inteqratoru: 1/s                   */

    /* ölçmələr və təxminlər */
    float i_meas;    /* A                                                */
    float vbus;      /* V                                                */
    float vel_motor; /* rad/s, motor valı                                */
    float pos_motor; /* rad, motor encoderindən çıxışa çevrilmiş         */
    float pos_out;   /* rad, çıxış encoderi                              */
    bool  out_valid;

    /* istinadlar və çıxışlar */
    float i_ref;   /* A                                                  */
    float vel_ref; /* rad/s, motor valı                                  */
    float v_out;   /* V, körpüyə verilən orta gərginlik                  */
    float duty;    /* -1..1                                              */

    /* komandalar və trayektoriya (çıxış valı) */
    float target;  /* son mövqe hədəfi                                   */
    float sp_pos;  /* profil üzrə cari setpoint                          */
    float sp_vel;
    float corr;    /* dual düzəliş                                       */
    bl_t  bl;      /* boşluq kompensasiyası (bl.off, bl.b_est)           */
    float st_pos;  /* stream rejimi: xaricdən gələn setpoint             */
    float st_vel;
    bool  streaming; /* true: setpoint-i stream verir, trapezoid söndürülüb */
    bool  stopping;  /* quick stop icra olunur (acc_stop ilə)            */
    float vel_cmd; /* velocity rejimi                                    */
    float cur_cmd; /* current rejimi                                     */

    mc_mode_t mode;
    uint32_t  fault;

    /* --- daxili vəziyyət --- */
    uint32_t tick;
    float    ts_isr, ts_vel, ts_pos;
    float    rad_per_cnt_m, rad_per_cnt_o;
    float    ci, vi;      /* cərəyan (V) və sürət (A) inteqratorları  */
    bool     m_init;
    uint16_t m_last_raw;
    int32_t  m_count;
    int32_t  m_ref_count; /* motor-çıxış hizalanması (mc_enable-də)    */
    float    m_ref_pos;
    int32_t  obs_base;    /* müşahidəçi mövqeyi: tam hissə, count       */
    float    obs_pos;     /* müşahidəçi mövqeyi: kəsr hissə, count      */
    float    obs_vel;     /* count/s                                    */
    bool     o_init;
    uint16_t o_last_raw;
    int32_t  o_count;

    mci_t id; /* identifikasiya: konfiqurasiya, vəziyyət, nəticələr (mc_reconfigure saxlayır) */
} mc_t;

/* Konfiqurasiya və işə salma */
void mc_default_config(mc_config_t *cfg);
void mc_init(mc_t *m, const mc_config_t *cfg);
/* cfg.backlash / bl_learn / i_max dəyişəndən sonra boşluq kompensatorunu yenidən qur (söndürülmüş halda). */
void mc_backlash_setup(mc_t *m);
void mc_compute_gains(mc_t *m);
/* Söndürülmüş halda cfg-nin istənilən sahəsi dəyişəndən sonra (R, L, Kt, J, reduksiya, CPR, bandwidth ...):
 * nüvəni yenidən qurur. Xəta bitləri və öyrənilmiş b̂ saxlanılır. İşləyərkən çağırılsa false qaytarır. */
bool mc_reconfigure(mc_t *m);

/* Rejim idarəsi. mc_enable() xəta varsa heç nə etmir: əvvəl mc_clear_faults(). */
void mc_enable(mc_t *m, mc_mode_t mode);
void mc_disable(mc_t *m);
void mc_clear_faults(mc_t *m);
/* Xarici xəta (MC_FAULT_DRIVER / OVERTEMP / OVERVOLTAGE ...): bitləri qoyur və dərhal söndürür.
 * ISR ilə eyni kontekstdən (və ya kritik bölmədən) çağırın. */
void mc_external_fault(mc_t *m, uint32_t bits);

/* Parametrlərin identifikasiyası (mc_ident.h). Yalnız söndürülmüş, xətasız halda; ~1.8 s ərzində oynaq
 * cfg->travel qədər hər iki tərəfə fırlanır. Vəziyyət və nəticələr: m->id.state / err / res.
 * mc_disable() və hər xəta onu dayandırır (MCI_E_ABORT / MCI_E_CURRENT). */
bool mc_ident_start(mc_t *m, const mci_config_t *cfg);

/* Komandalar (çıxış valı üzrə) */
void mc_set_position(mc_t *m, float pos_rad);
void mc_set_velocity(mc_t *m, float vel_rad_s);
void mc_set_current(mc_t *m, float amps);

/* Stream rejimi: hər mövqe döngüsü addımında (1 kHz) hazır setpoint və sürət
 * feedforward verilir (məs. CAN-dan gələn interpolyasiya olunmuş trayektoriya).
 * mc_set_position() və ya mc_quick_stop() stream rejimindən çıxarır. */
void mc_set_stream(mc_t *m, float pos_rad, float vel_rad_s);
/* Cari sürətdən acc_stop təcili ilə dayan və mövqeyi saxla. */
void mc_quick_stop(mc_t *m);

/* Hardware tərəfi.
 * mc_pos_tick_next() true qaytarırsa, növbəti mc_isr() mövqe döngüsünü işlədəcək:
 * çıxış encoderini həmin çağırışdan əvvəl oxuyub mc_output_encoder_update()-ə verin. */
bool  mc_pos_tick_next(const mc_t *m);
void  mc_output_encoder_update(mc_t *m, uint16_t raw, bool valid);
float mc_isr(mc_t *m, uint16_t motor_enc_raw, float i_meas, float vbus);

/* daxili: motor_ctrl.c ↔ mc_ident.c */
float mci_isr(mc_t *m, bool tick_ms);
void  mci_stop(mc_t *m, uint8_t err);

/* Seçilmiş feedback rejimi üzrə cari mövqe, rad */
float mc_get_position(const mc_t *m);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_CTRL_H */
