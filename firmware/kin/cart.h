/*
 * cart — master üçün Kartezian hərəkət: alət SE(3) geodeziki (vint hərəkəti) boyunca gedir,
 * oynaq hədəfləri hər stream dövründə Lie qrupu servosu ilə hesablanır. Portativ C, float.
 *
 *   cart_init()     — cari oynaq mövqeləri ilə (node-ların INFO/STATUS-ından)
 *   cart_move_to()  — yeni hədəf poza (base_link çərçivəsində) və ya cart_move_rel() (alət çərçivəsində)
 *   cart_step()     — hər stream periodunda bir dəfə; sonra c->q[] node-lara STREAM kimi göndərilir
 *   cart_stop()     — yol üzrə yavaşıyıb dayan (sürət kəsilmədən)
 *
 * Seqment: T₀ — başlanğıc istinad poza, ξ = log(T₀⁻¹·T₁)
 *   T_d(τ) = T₀·exp(s(τ)·ξ),  V_d = ṡ·ξ  (gövdə twist-i, istiqaməti sabitdir)
 *   s(τ) — 5-ci dərəcə min-jerk profil: sürət və təcil uclarda 0.
 *   Müddət: alətin xətti/bucaq sürəti və təcili limitlərindən (ṡ_maks = 1.875/T, s̈_maks = 5.774/T²).
 *
 * Servo (kin_servo): V_b = Ad_E·V_d + Jl(e)·K·e, q̇ = Jb⁺·V_b, q ← q + q̇·dt.
 * Komanda edilən q inteqrallanır, amma xəta hər dövrdə FK(q)-dən mütləq hesablanır, ona görə
 * float yuvarlaqlaşdırması yığılmır. Node-lar q-nu öz döngüləri ilə izləyir.
 *
 * Qorumalar:
 *   - hədəf əvvəlcə IK ilə yoxlanır: çatılmazdırsa (və ya oynaq limitindən kənardadırsa) rədd edilir;
 *   - oynaq sürəti qd_max-ı keçsə, istinad vaxtı yavaşıdılır (yol eyni qalır, CART_F_VEL_LIMIT);
 *   - oynaq limitinə dirənsə və ya alət yoldan err_p_max / err_r_max-dan çox çıxsa (singulyarlıq),
 *     hərəkət dərhal dayanır: CART_FAULT. cart_reset() ilə ölçülən mövqedən yenidən başlanır.
 *
 * Nümunə: host/master_demo.c (-c). Hər stream dövründə (2 ms):
 *     cart_step(&c);
 *     for (j) master.j[j].target = lround(c.q[j] · 18000/π);   // rad -> cdeg
 *     cm_send_stream(&master);
 * Vaxt: cart_step ~16 000 instruksiya (make bench), cart_move_to əlavə ~48 000 (IK yoxlaması).
 */
#ifndef CART_H
#define CART_H

#include <stdbool.h>
#include <stdint.h>

#include "kin.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CART_IDLE     = 0, /* son hədəfi saxlayır                    */
    CART_MOVING   = 1,
    CART_STOPPING = 2, /* cart_stop(): yol üzrə yavaşıyır       */
    CART_FAULT    = 3, /* q dəyişmir; cart_reset() lazımdır     */
} cart_state_t;

#define CART_F_UNREACHABLE (1u << 0) /* cart_move_to: IK həll tapmadı                         */
#define CART_F_JOINT_LIMIT (1u << 1) /* hərəkət zamanı oynaq limitinə dirəndi                 */
#define CART_F_TRACKING    (1u << 2) /* alət yoldan çıxdı (singulyarlıq) və ya DLS alınmadı    */
#define CART_F_VEL_LIMIT   (1u << 3) /* məlumat: oynaq sürəti limitinə görə yavaşıdı            */

typedef struct {
    float           dt;        /* s, cart_step() periodu (= stream periodu)              */
    float           v_max;     /* m/s, alətin xətti sürəti                                */
    float           w_max;     /* rad/s, alətin bucaq sürəti                              */
    float           a_max;     /* m/s²                                                     */
    float           alpha_max; /* rad/s²                                                   */
    float           t_min;     /* s, seqmentin minimum müddəti                             */
    float           t_stop;    /* s, cart_stop()-da maksimum yavaşıma müddəti              */
    float           err_p_max; /* m, istinaddan icazə verilən maksimum mövqe xətası        */
    float           err_r_max; /* rad, eyni, oriyentasiya                                  */
    kin_servo_cfg_t servo;
} cart_cfg_t;

typedef struct {
    const kin_chain_t *chain;
    cart_cfg_t         cfg;
    cart_state_t       state;
    uint32_t           flags;

    float q[KIN_MAX_J];  /* rad: komanda, node-lara gedir */
    float qd[KIN_MAX_J]; /* rad/s                         */

    /* cari seqment */
    lie_se3_t T0;
    float     xi[6];
    float     dur;  /* s                                       */
    float     tau;  /* s, seqment vaxtı (yavaşıdıla bilər)      */
    float     rate; /* dτ/dt: 1, oynaq sürəti limitində < 1     */
    float     s, sd;
    /* dayanma profili: s = s0 + sd0·(t − t²/(2·t_s)) */
    float s0, sd0, t_s, t_in;

    lie_se3_t Td;   /* cari istinad poza                       */
    float     e[6]; /* son xəta log(FK(q)⁻¹·T_d)               */
    float     e_p_peak, e_r_peak; /* seqment ərzində maksimum   */
} cart_t;

void cart_default_config(cart_cfg_t *cfg);
void cart_init(cart_t *c, const kin_chain_t *chain, const cart_cfg_t *cfg, const float *q);
/* Ölçülən mövqedən yenidən başla (FAULT-dan sonra və ya node-lar başqa yerdədirsə). */
void cart_reset(cart_t *c, const float *q);

/* false: CART_MOVING/STOPPING/FAULT vəziyyətindədir və ya hədəf çatılmazdır (CART_F_UNREACHABLE). */
bool cart_move_to(cart_t *c, const lie_se3_t *T_goal);
/* Alət çərçivəsində nisbi hərəkət: T_goal = T_d·exp(ξ). */
bool cart_move_rel(cart_t *c, const float xi_tool[6]);
void cart_stop(cart_t *c);

void cart_step(cart_t *c);

#ifdef __cplusplus
}
#endif

#endif /* CART_H */
