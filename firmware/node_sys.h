/*
 * node_sys — node-un "sistem" qatı: motor növündən və MCU-dan asılı deyil (portativ, host-da test olunur).
 *
 * can_node ilə motor nüvəsinin (axis_dc / axis_stepper) arasına girir və onların görmədiyi işləri görür:
 *
 *   - tormoz ardıcıllığı: ENABLE → motor mövqeyi saxlayır → tormoz açılır → brake_release_ms sonra
 *     "enabled" (stream yalnız bundan sonra qəbul olunur); DISABLE → motor saxlayır, tormoz bağlanır →
 *     brake_engage_ms sonra motor söndürülür; xəta → dərhal söndür və tormozla.
 *   - platforma qorumaları: temperatur (histerezisli), sürücü xətası (BKIN / DIAG), step lövhəsində Vbus;
 *     nüvəyə ext_fault() ilə ötürülür (MC_FAULT_* / SC_FAULT_* bitləri 5..7, 1).
 *   - platforma parametrləri (CP_PAR_NODE_ID, VBUS, TEMP, RESET_CAUSE, SYS_FLAGS ...) və komandalar
 *     (CP_CMD_SAVE, REBOOT, RESET_PARAMS) — parametrləri param_store vasitəsilə flash-da saxlayır.
 *   - CP_CMD_IDENT: tormozu açır, nüvədə identifikasiyanı başladır, bitəndə / DISABLE / ESTOP / xətada
 *     tormozu bağlayır.
 *
 * Kontekstlər:
 *   ISR (1 kHz, cn_rx/cn_tick_1ms ilə eyni):  nsys_tick_1ms(), can_node-un bütün çağırışları
 *   əsas döngü:                               nsys_save_take() / nsys_save_done(), nsys_reboot_due()
 * Aralarındakı əlaqə tək bir vəziyyət baytıdır (hər keçidi yalnız bir tərəf yazır).
 */
#ifndef NODE_SYS_H
#define NODE_SYS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "can_node.h"
#include "param_store.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NSYS_FMT_MAGIC  0x4E530001u /* "NS" v1: faydalı yükün formatı                         */
#define NSYS_MAX_PARAMS 96u
#define NSYS_PAYLOAD_W  (3u + 2u * NSYS_MAX_PARAMS)
#define NSYS_REBOOT_MS  20u         /* REBOOT ACK-ı ilə reset arasında (ACK çıxsın)           */
#define NSYS_VBUS_DEB   5u          /* ms: step lövhəsində Vbus xətası üçün ardıcıl ölçmələr  */

/* nüvənin bit mənaları (motor_ctrl.h / stepper_ctrl.h ilə eyni) */
#define NSYS_F_UNDERVOLTAGE (1u << 1)
#define NSYS_F_DRIVER       (1u << 5)
#define NSYS_F_OVERTEMP     (1u << 6)
#define NSYS_F_OVERVOLTAGE  (1u << 7)

/* Port hər 1 ms ölçmələri verir */
typedef struct {
    float vbus;         /* V                                                          */
    float temp_c;       /* °C                                                         */
    bool  temp_present; /* lövhədə temperatur sensoru var                             */
    bool  temp_ok;      /* sensor qırıq/qısa qapanmış deyil                           */
    bool  driver_fault; /* BKIN (gate driver nFAULT) / TMC DIAG / DRV_STATUS           */
    bool  hw_ready;     /* kalibrləmə bitib, sürücü konfiqurasiya olunub               */
} nsys_meas_t;

typedef struct {
    uint8_t        dev_type;        /* CP_DEV_*                                              */
    uint8_t        node_id_default; /* flash-da qeyd yoxdursa                                */
    bool           has_brake;       /* lövhədə tormoz çıxışı var                             */
    uint16_t       brake_release_ms;
    uint16_t       brake_engage_ms;
    float          temp_max, temp_hyst; /* °C                                                */
    float          vbus_min, vbus_max;  /* V; > 0 isə node_sys yoxlayır (DC-də nüvə özü, 20 kHz) */
    const uint8_t *persist;         /* saxlanılan parametrlər, yükləmə ardıcıllığı ilə     */
    size_t         n_persist;
    uint32_t       fw_version;
} nsys_config_t;

typedef struct {
    void *user;
    void (*ext_fault)(void *user, uint32_t bits);               /* mc_/sc_external_fault          */
    void (*clear_hw)(void *user);                               /* CLEAR_FAULT: aparat latch-ları */
    bool (*read_param)(void *user, uint8_t id, int32_t *value); /* port statistikası (NULL ola bilər) */
} nsys_port_t;

/* NS_ID_PREP: CP_CMD_IDENT qəbul edildi, tormoz açılır (brake_release_ms); NS_IDENT: identifikasiya gedir
 * (nüvə MC_MODE_IDENT-dədir, can_node üçün oynaq "aktiv deyil": ENABLE / stream rədd edilir) */
typedef enum { NS_OFF = 0, NS_ENABLING, NS_ON, NS_DISABLING, NS_ID_PREP, NS_IDENT } nsys_state_t;
typedef enum { NS_SAVE_IDLE = 0, NS_SAVE_REQ, NS_SAVE_WRITING, NS_SAVE_DONE } nsys_save_t;

/* Saxlanılan parametrlərin default siyahıları (yükləmə ardıcıllığı: model → istiqamət/sıfır → limitlər →
 * boşluq → platforma) */
extern const uint8_t NSYS_PERSIST_DC[];
extern const size_t  NSYS_N_PERSIST_DC;
extern const uint8_t NSYS_PERSIST_STEP[];
extern const size_t  NSYS_N_PERSIST_STEP;

typedef struct {
    nsys_config_t    cfg;
    nsys_port_t      port;
    const cn_axis_t *inner;
    cn_axis_t        outer; /* can_node bunu görür */
    cn_node_t       *cn;

    nsys_state_t st;
    uint16_t     timer;
    bool         brake_release;
    nsys_meas_t  meas;
    bool         ot_latched;
    uint8_t      uv_cnt, ov_cnt;

    uint8_t  node_id;    /* hazırda istifadə olunan */
    uint8_t  node_id_cfg; /* saxlanılan / növbəti açılışda */
    uint32_t sys_flags;  /* CP_SYS_*                */
    uint32_t reset_cause, crash_pc;
    volatile uint32_t ms;

    /* SAVE / RESET_PARAMS */
    volatile uint8_t save_state; /* nsys_save_t */
    uint8_t          save_op;
    bool             save_ok;
    uint32_t         payload[NSYS_PAYLOAD_W];
    uint32_t         payload_n;
    bool             have_saved;
    uint32_t         saved_crc, saved_n;
    uint32_t         n_rejected; /* son yükləmədə qəbul edilməyən parametrlər */

    volatile bool    reboot_req;
    uint32_t         reboot_at;
} nsys_t;

void             nsys_init(nsys_t *s, const nsys_config_t *cfg, const nsys_port_t *port, const cn_axis_t *inner);
const cn_axis_t *nsys_axis(nsys_t *s);                 /* cn_init-ə bunu verin */
void             nsys_attach(nsys_t *s, cn_node_t *cn); /* cn_init-dən sonra   */

/* Açılışda, interruptlar işə düşməzdən əvvəl: flash-dakı qeydi tətbiq et (NULL/0 = qeyd yoxdur). */
bool    nsys_load(nsys_t *s, const uint32_t *payload, uint32_t n_words);
uint8_t nsys_node_id(const nsys_t *s);
void    nsys_set_boot_info(nsys_t *s, uint32_t reset_cause, uint32_t crash_pc);
void    nsys_set_flag(nsys_t *s, uint32_t flag, bool on);

/* ISR, hər 1 ms, cn_tick_1ms()-dən sonra */
void nsys_tick_1ms(nsys_t *s, const nsys_meas_t *m);
bool nsys_brake_release(const nsys_t *s);

/* Əsas döngü */
bool nsys_save_take(nsys_t *s, const uint32_t **payload, uint32_t *n_words);
void nsys_save_done(nsys_t *s, bool ok);
bool nsys_reboot_due(const nsys_t *s);

/* Cari parametrlərin snapshot-u (SAVE-in yazacağı faydalı yük); n sözü qaytarır */
uint32_t nsys_snapshot(nsys_t *s, uint32_t *dst, uint32_t max_words);

#ifdef __cplusplus
}
#endif

#endif /* NODE_SYS_H */
