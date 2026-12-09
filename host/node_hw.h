/*
 * node_hw — bir virtual sürücü lövhəsi: STM32-də işləyəcək firmware (can_node + axis_* +
 * motor_ctrl / stepper_ctrl + backlash) və onun "aparatı" (motor, reduktor, encoderlər, səs-küy).
 *
 * İki istifadəçisi var, ikisi də eyni kodla işləyir:
 *   host/node_emu.c         — yük də modeldədir (sim/plant.c), real vaxt, CAN üzərindən
 *   robot_arm_gazebo plugin — yük Gazebo-dadır: qolun real kütləsi, ətaləti, qravitasiyası.
 *                             nhw_phys_step_ext() reduktor momentini qaytarır, plugin onu oynağa tətbiq edir.
 *
 * Vaxt: fizika addımı NHW_DT (10 µs), firmware ISR hər 5 addımda (20 kHz), mövqe döngüsü və CAN 1 kHz.
 *
 * Firmware qatları STM32 lövhəsindəki ilə eynidir (firmware/stm32/app/node_main.c):
 *   can_node  →  node_sys (tormoz ardıcıllığı, platforma qorumaları/parametrləri, SAVE/REBOOT)  →  axis_*
 * Parametrlər RAM-dakı "flash"-a (iki sektor, firmware/param_store.c) yazılır; node_emu onu fayla da yaza
 * bilər (-s), onda SAVE edilmiş parametrlər prosesin yenidən başlamasından sonra da qalır. REBOOT komandası
 * firmware-i sıfırdan qurur (flash qalır, fiziki vəziyyət — motorun mövqeyi — qalır), STM32-dəki kimi.
 */
#ifndef NODE_HW_H
#define NODE_HW_H

#include <stdbool.h>
#include <stdint.h>

#include "can_node.h"
#include "canproto.h"
#include "motor_ctrl.h"
#include "node_sys.h"
#include "param_store.h"
#include "plant.h"
#include "stepper_ctrl.h"
#include "stepper_plant.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NHW_DT       1e-5 /* fizika addımı, s          */
#define NHW_ISR_DIV  5u   /* ISR = hər 5 addım: 20 kHz */
#define NHW_RXQ      128u
#define NHW_FLASH_W  1024u /* bir "flash" sektoru, söz (STM32-də 4096: burada sektor keçidi tez-tez yoxlanılır) */
#define NHW_VBUS_STEP 24.0 /* step lövhəsinin qida gərginliyi, V (stepper_plant Vbus modelləşdirmir) */

typedef enum { NHW_DC = 0, NHW_STEP = 1, NHW_GRIP = 2 } nhw_kind_t;

typedef struct {
    nhw_kind_t  kind;
    int         fb; /* mc_feedback_t və ya sc_feedback_t */
    const char *name;
} nhw_def_t;

/* Qolun standart konfiqurasiyası: J1..J4 DC + ikili döngü, J5 step açıq döngü, J6 step + çıxış encoderi,
 * J7 tutucu (step + T8 vint). */
#define NHW_ARM_N 7
extern const nhw_def_t NHW_ARM[NHW_ARM_N];

typedef void (*nhw_send_fn)(void *user, const cp_frame_t *f);

typedef struct {
    nhw_kind_t      kind;
    unsigned        isr_phase; /* ISR-lərin node-lar arasında paylanması (fizika addımı) */
    unsigned long   k;         /* fizika addımı sayğacı                                  */
    plant_t         pl;        /* DC                                                      */
    mc_t            mc;
    double          V;
    stepper_plant_t sp;        /* step                                                    */
    sc_t            sc;
    cn_axis_t       axis;
    cn_node_t       node;
    cp_frame_t      rx[NHW_RXQ];
    unsigned        rx_h, rx_t;
    unsigned long   n_rx_ovf;
    bool            brake;     /* DC: motor valında tormoz (Gazebo: qravitasiya). node_sys idarə edir:
                                  ENABLE → tormoz açılır → 30 ms sonra ACK; DISABLE → motor saxlayır,
                                  tormoz bağlanır → 50 ms sonra söndürülür. nhw_init/nhw_reconfigure-dən
                                  əvvəl qoyulmalıdır (açılışda oxunur). */

    /* firmware-in sistem qatı və onun "flash"-ı */
    nsys_t          ns;
    ps_t            ps;
    ps_flash_t      fl;
    uint32_t        flash[2][NHW_FLASH_W];
    bool            flash_dirty; /* SAVE / silmə oldu: node_emu fayla yazsın, sonra false etsin */
    unsigned        n_boot;

    /* aparatın ölçmələri (testlər xəta inyeksiyası üçün dəyişə bilər) */
    double          temp_c;    /* lövhənin temperaturu, °C (default 25)        */
    bool            drv_fault; /* gate driver nFAULT / TMC DIAG                */
    double          vbus_step; /* step lövhəsinin Vbus-u (DC: n->pl.Vbus)       */

    /* açılış üçün (REBOOT firmware-i yenidən qurur) */
    int             idx, fb;
    float           i_max;
    bool            bl_comp;
    nhw_send_fn     send;
    void           *user;
} nhw_t;

/* idx: 0-dan (node id = idx + 1). bl_comp: reduktor boşluğunun kompensasiyası (firmware/backlash.c).
 * Bütün oynaqlar 0°-dən başlayır (açıq döngülü step motorun homing-i yoxdur). Parametrləri (n->pl, n->sp,
 * n->mc.cfg ...) nhw_init-dən sonra dəyişmək üçün: dəyişib nhw_reconfigure() çağırın. */
void nhw_init(nhw_t *n, int idx, const nhw_def_t *d, bool bl_comp, nhw_send_fn send, void *user);
/* Bus-dan gələn çərçivə: növbəyə (firmware onu növbəti 1 ms-lik addımda oxuyur). false = növbə dolub. */
bool nhw_rx_push(nhw_t *n, const cp_frame_t *f);
/* n->pl / n->sp / n->brake dəyişəndən sonra firmware-i yenidən qur (enable-dan əvvəl). Bu, MCU-nun yenidən
 * açılması kimidir: default konfiqurasiya plant-dan, sonra flash-da saxlanılan parametrlər üstünə yazılır. */
void nhw_reconfigure(nhw_t *n, float i_max, bool bl_comp);
/* MCU reset: firmware sıfırdan (flash və fiziki vəziyyət qalır). cause: CP_RST_* (RESET_CAUSE parametri). */
void nhw_reboot(nhw_t *n, uint32_t cause);
uint8_t nhw_node_id(const nhw_t *n); /* hazırda istifadə olunan CAN node ID-si (flash-dakı NODE_ID) */

/* Bir fizika addımı (NHW_DT), lazım olanda firmware ISR-i də. Yük modeldədir. */
void   nhw_phys_step(nhw_t *n);
/* Eyni, amma yük xaricdədir: th_L, w_L — çıxış valının vəziyyəti (rad, rad/s). Qaytarır: yükə moment, Nm.
 * n->brake = true olan DC node söndürüləndə motor valı bərkidilir: yük reduktorun yayı + boşluğu üzərində asılır. */
double nhw_phys_step_ext(nhw_t *n, double th_L, double w_L);

double  nhw_out_pos(const nhw_t *n);   /* rad, çıxış valının həqiqi mövqeyi             */
bool    nhw_powered(const nhw_t *n);   /* sürücü aktivdir (yoxsa: tormoz)                */
uint8_t nhw_state(const nhw_t *n);     /* CP_ST_*                                        */

#ifdef __cplusplus
}
#endif

#endif /* NODE_HW_H */
