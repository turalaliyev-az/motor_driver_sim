/*
 * kin — robot qolunun kinematikası Lie qrupları ilə (eksponensiallar hasili, PoE). Portativ C, float.
 *
 * Master üçündür (ESP32-S3 və ya PC): bütün oynaqları birlikdə görən yer odur. Node-lar (STM32)
 * hər biri bir oynağı idarə edir. Onların bucağı SO(2)-dir: kommutativdir, bütün kommutatorlar
 * sıfırdır və bucaq orada tam ədədli encoder sayğacı ilə itkisiz izlənir (motor_ctrl.c).
 *
 *   T(q)  = exp([S₁]q₁)·exp([S₂]q₂)⋯exp([Sₙ]qₙ)·M          irəli kinematika
 *   Jsᵢ   = Ad(exp([S₁]q₁)⋯exp([Sᵢ₋₁]qᵢ₋₁))·Sᵢ             fəza Yakobianı
 *   Jb    = Ad(T⁻¹)·Js                                     gövdə Yakobianı
 *
 * Tərs kinematika (Nyuton-Rafson SE(3)-də):
 *   e = log(T(q)⁻¹·T_hədəf),  Δq = Jbᵀ(JbJbᵀ + λ²I)⁻¹·e
 *   Dəqiq Nyuton addımı Jl⁻¹(e)·Jb·Δq = e-dir. Amma Jl(e)·e = e (çünki [e, e] = 0), ona görə
 *   kvadrat Jb üçün bu, yuxarıdakı ilə eynidir: burada Yakobian düzəlişi lazım deyil.
 *
 * Kartezian servo (resolved-rate), hədəf T_d(t) gövdə twist-i V_d ilə hərəkət edir:
 *   E = T⁻¹·T_d,  e = log(E)
 *   d/dt e = Jl⁻¹(e)·(Ad_E·V_d − V_b)
 *   V_b = Ad_E·V_d + Jl(e)·K·e  =>  d/dt e = −K·e   (hər komponent öz sabiti ilə, dəqiq eksponensial)
 *   q̇  = Jb⁺·V_b
 *   K = diag(k_rot·I₃, k_lin·I₃). k_rot ≠ k_lin olanda Jl(e) = I + ½ad(e) + … vacibdir:
 *   ½[e, K·e] = ½(k_lin − k_rot)·(0, e_ω × e_v) qədər fərq yaradır. Jl-siz və ya Ad_E əvəzinə
 *   Ad_E⁻¹ (səhv sıra) ilə də xəta sıfıra gedir, amma yol dəqiq eksponensial olmur: fərq e² və
 *   e·|V_d| tərtibindədir (ölçmələr: sim/test_kin.c, bölmə 6).
 *   Böyük twist-də DLS və qd_max kəsilməsi də dəqiq eksponensiallığı pozur (kin_servo-nun qaytardığı əmsal).
 *
 * Resurslar (Cortex-M4F, -O2): lie.o 5.2 KB + kin.o 2.0 KB + cart.o 1.8 KB flash, statik RAM yoxdur,
 * stek ən çox ~1.2 KB (cart_step -> kin_servo -> lie_se3_jl -> q_block).
 * Hesablama həcmi (make bench): kin_servo ~15 000, kin_ik ~48 000 instruksiya — M4F-də təxminən
 * 0.1–0.2 ms və 0.3–0.6 ms (MCU-da ölçülməyib).
 * Robotun modeli: arm_model.{h,c} (tools/gen_kin_ref.py URDF-dən yaradır).
 */
#ifndef KIN_H
#define KIN_H

#include <stdbool.h>
#include <stdint.h>

#include "lie.h"

#ifdef __cplusplus
extern "C" {
#endif

#define KIN_MAX_J 8u

typedef struct {
    uint8_t   n;                   /* oynaq sayı (≤ KIN_MAX_J)                     */
    float     S[KIN_MAX_J][6];     /* fəza vint oxları q = 0-da: (ω, v)            */
    lie_se3_t M;                   /* alətin q = 0 pozası                          */
    float     q_min[KIN_MAX_J];    /* rad                                          */
    float     q_max[KIN_MAX_J];    /* rad                                          */
    float     qd_max[KIN_MAX_J];   /* rad/s                                        */
} kin_chain_t;

/* 6 × n Yakobian (sütun i = oynaq i-nin twist-i) */
typedef struct {
    float m[6][KIN_MAX_J];
} kin_jac_t;

void kin_fk(const kin_chain_t *c, const float *q, lie_se3_t *T);
void kin_fk_jacobian_space(const kin_chain_t *c, const float *q, lie_se3_t *T, kin_jac_t *Js);
void kin_fk_jacobian_body(const kin_chain_t *c, const float *q, lie_se3_t *T, kin_jac_t *Jb);

/* Sönümlü ən kiçik kvadratlar: dq = Jᵀ(JJᵀ + λ²I)⁻¹·V. λ = 0 və J singulyardırsa false. */
bool kin_dls(const kin_jac_t *J, uint8_t n, const float V[6], float lambda, float *dq);

typedef struct {
    float   tol_p;    /* m, mövqe xətası                                */
    float   tol_r;    /* rad, bucaq xətası                              */
    float   lambda;   /* DLS sönümü                                     */
    float   step_max; /* rad, bir addımda oynağın maksimum dəyişməsi    */
    uint8_t max_iter;
} kin_ik_cfg_t;

void kin_ik_default(kin_ik_cfg_t *cfg);
/* q: girişdə başlanğıc nöqtə, çıxışda həll. iters NULL ola bilər. Limitlər hər addımda tətbiq olunur. */
bool kin_ik(const kin_chain_t *c, const lie_se3_t *T_goal, float *q, const kin_ik_cfg_t *cfg, uint8_t *iters);

typedef struct {
    float k_rot;  /* 1/s, oriyentasiya xətasının sönmə sürəti    */
    float k_lin;  /* 1/s, mövqe xətasının sönmə sürəti           */
    float lambda; /* DLS sönümü                                  */
} kin_servo_cfg_t;

/* q̇-ni hesablayır. V_d — hədəfin gövdə twist-i (NULL = hədəf hərəkətsiz). e (NULL ola bilər) —
 * log xətası. q̇ hər hansı oynaqda qd_max-ı keçsə, bütün vektor eyni nisbətdə kiçildilir
 * (istiqamət, yəni Kartezian yol saxlanılır). Qaytarır: kiçiltmə əmsalı (1 = kiçiltmə yoxdur),
 * DLS alınmasa 0 (q̇ = 0). */
float kin_servo(const kin_chain_t *c, const float *q, const lie_se3_t *T_d, const float V_d[6],
                const kin_servo_cfg_t *cfg, float *qd, float e[6]);

#ifdef __cplusplus
}
#endif

#endif /* KIN_H */
