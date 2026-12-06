/*
 * lie — SO(3), SE(3) Lie qrupları və onların cəbrləri so(3), se(3). Portativ C, yalnız float.
 *
 * Python versiyası ilə eyni qaydalar və adlar
 * (ros2_ws/src/robot_arm_manipulation/robot_arm_manipulation/lie.py):
 *
 *   twist  ξ = (ω, v) ∈ R⁶       — əvvəl fırlanma, sonra xətti hissə (Lynch & Park)
 *   kommutator [ξ₁, ξ₂] = ad(ξ₁)·ξ₂ = (ω₁×ω₂, ω₁×v₂ + v₁×ω₂) = vee(ξ̂₁ξ̂₂ − ξ̂₂ξ̂₁)
 *   Ad_T = [[R, 0], [p̂R, R]],  Ad(exp ξ) = exp(ad ξ)
 *
 *   Sol Yakobian:  exp(ξ + δ) ≈ exp(Jl(ξ)·δ)·exp(ξ),   log(exp(δ)·exp(ξ)) ≈ ξ + Jl⁻¹(ξ)·δ
 *   Sağ Yakobian:  exp(ξ + δ) ≈ exp(ξ)·exp(Jr(ξ)·δ),   log(exp(ξ)·exp(δ)) ≈ ξ + Jr⁻¹(ξ)·δ
 *   Jl(ξ) = Σ adⁿ/(n+1)! = Ad(exp ξ)·Jr(ξ),   Jr(ξ) = Jl(−ξ)
 *
 * Qrup kommutativ deyil: exp(a)·exp(b) ≠ exp(a + b). Fərqi kommutatorlar verir (BCH):
 *   log(exp a · exp b) = a + b + ½[a,b] + 1/12([a,[a,b]] − [b,[a,b]]) − 1/24[b,[a,[a,b]]] + O(|ξ|⁵)
 *
 * Ədədi dəqiqlik (float32, eps = 6e-8):
 *   - θ < 1 olanda əmsallar Teylor sırası ilə, θ ≥ 1 olanda qapalı düsturla hesablanır.
 *     (1−cosθ)/θ² kimi ifadələrdə ixtisar (cancellation) xətası belə ən çox ~1e-7 olur.
 *   - so3_log kvaternion vasitəsilədir: θ → π-də də dayanıqlıdır.
 *   - Çoxlu vurmadan sonra R ortoqonallığını itirir (~eps hər vurmada): lie_so3_normalize().
 *   - double istifadə olunmur: Cortex-M4F və ESP32-S3 FPU-su yalnız float dəstəkləyir.
 *
 * Çıxış arqumenti girişlə eyni yaddaş ola bilər (hamısı əvvəl müvəqqəti dəyişənə yazılır).
 */
#ifndef LIE_H
#define LIE_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float m[3][3];
} lie_mat3_t;

typedef struct {
    float m[6][6];
} lie_mat6_t;

/* SE(3) elementi: T = [[R, p], [0, 1]] */
typedef struct {
    lie_mat3_t R;
    float      p[3];
} lie_se3_t;

/* ---- so(3) / SO(3) ---- */
void lie_hat3(const float w[3], lie_mat3_t *W);
void lie_so3_exp(const float phi[3], lie_mat3_t *R);
void lie_so3_log(const lie_mat3_t *R, float phi[3]);
void lie_so3_jl(const float phi[3], lie_mat3_t *J);
void lie_so3_jr(const float phi[3], lie_mat3_t *J);
void lie_so3_jl_inv(const float phi[3], lie_mat3_t *J); /* θ = 2π-də cırlaşır */
void lie_so3_jr_inv(const float phi[3], lie_mat3_t *J);
void lie_so3_normalize(lie_mat3_t *R);                  /* ən yaxın ortonormal matrisə qaytar */

/* ---- se(3) / SE(3) ---- */
void lie_se3_identity(lie_se3_t *T);
void lie_se3_mul(const lie_se3_t *A, const lie_se3_t *B, lie_se3_t *C); /* C = A·B */
void lie_se3_inv(const lie_se3_t *T, lie_se3_t *Ti);
void lie_se3_exp(const float xi[6], lie_se3_t *T);
void lie_se3_log(const lie_se3_t *T, float xi[6]);
void lie_se3_normalize(lie_se3_t *T);

void lie_se3_Ad(const lie_se3_t *T, lie_mat6_t *Ad);
void lie_se3_Ad_mul(const lie_se3_t *T, const float xi[6], float out[6]); /* Ad_T·ξ, 6×6 qurmadan */
void lie_se3_ad(const float xi[6], lie_mat6_t *a);
void lie_se3_bracket(const float a[6], const float b[6], float out[6]); /* [a, b] */

void lie_se3_jl(const float xi[6], lie_mat6_t *J);
void lie_se3_jr(const float xi[6], lie_mat6_t *J);
void lie_se3_jl_inv(const float xi[6], lie_mat6_t *J);
void lie_se3_jr_inv(const float xi[6], lie_mat6_t *J);

/* log(exp(a)·exp(b)), 4-cü tərtib BCH. Xəta O(|ξ|⁵): kiçik addımlar üçündür
 * (məs. iki ardıcıl dövr arasındakı twist-lər). Böyük twist-lər üçün dəqiq yol:
 * lie_se3_exp + lie_se3_mul + lie_se3_log. */
void lie_se3_bch(const float a[6], const float b[6], float out[6]);

/* SE(3) geodezik: T0·exp(s·log(T0⁻¹T1)), s ∈ [0, 1] */
void lie_se3_interp(const lie_se3_t *T0, const lie_se3_t *T1, float s, lie_se3_t *T);

/* y = A·x (6×6) */
void lie_mat6_mul_vec(const lie_mat6_t *A, const float x[6], float y[6]);

#ifdef __cplusplus
}
#endif

#endif /* LIE_H */
