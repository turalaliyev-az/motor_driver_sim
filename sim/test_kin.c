/*
 * test_kin — firmware/kin (lie + kin, float32) üçün testlər.
 *
 *  1. Dəqiqlik: float32 C nəticələri Python-un double nəticələri ilə (sim/kin_ref.h, tools/gen_kin_ref.py)
 *  2. Lie cəbrinin eynilikləri: kommutator, Yakobi eyniliyi, Jl·Jl⁻¹ = I, Jl = Ad·Jr
 *  3. BCH: kommutatorların sırası
 *  4. Robot: FK, gövdə Yakobianı
 *  5. IK
 *  6. Kartezian servo: düzgün qanun dəqiq eksponensial verir; Jl-siz və səhv Ad sırası ilə nə olur
 *  7. Çoxlu vurmada float drifti və normallaşdırma
 *  8. Kartezian hərəkət qatı (cart): demo proqramı, dayanma, limitlər, xətalar
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "arm_model.h"
#include "cart.h"
#include "cart_program.h"
#include "kin.h"
#include "kin_ref.h"
#include "lie.h"

static int n_pass, n_fail;

#define CHECK(cond)                                                     \
    do {                                                                \
        if (cond) {                                                     \
            n_pass++;                                                   \
        } else {                                                        \
            n_fail++;                                                   \
            printf("  UĞURSUZ: %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        }                                                               \
    } while (0)

#define PI_D 3.14159265358979323846

/* UTF-8 sətri ekranda `width` simvol enində çap et */
static void print_pad(const char *s, int width)
{
    int n = 0;
    for (const char *c = s; *c; c++) {
        n += ((*c & 0xC0) != 0x80);
    }
    printf("%s%*s", s, width > n ? width - n : 0, "");
}

static float norm3f(const float v[3])
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static double maxd(double a, double b)
{
    return a > b ? a : b;
}

/* ---------------- sadə RNG ---------------- */
static unsigned rng_state = 12345u;
static double   urand(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return (double)rng_state / 4294967296.0;
}
static double nrand(void)
{
    double u = urand(), v = urand();
    if (u < 1e-12) {
        u = 1e-12;
    }
    return sqrt(-2.0 * log(u)) * cos(2.0 * PI_D * v);
}

/* ---------------- köməkçilər ---------------- */
static void to_f(const double *in, float *out, int n)
{
    for (int i = 0; i < n; i++) {
        out[i] = (float)in[i];
    }
}

static double err_R(const lie_mat3_t *A, const double B[3][3])
{
    double e = 0.0;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            e = maxd(e, fabs((double)A->m[i][j] - B[i][j]));
        }
    }
    return e;
}

static double err_v(const float *a, const double *b, int n)
{
    double e = 0.0;
    for (int i = 0; i < n; i++) {
        e = maxd(e, fabs((double)a[i] - b[i]));
    }
    return e;
}

static double err_m6(const lie_mat6_t *A, const double B[6][6])
{
    double e = 0.0;
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            e = maxd(e, fabs((double)A->m[i][j] - B[i][j]));
        }
    }
    return e;
}

static void hat6(const float xi[6], float X[4][4])
{
    lie_mat3_t W;
    lie_hat3(xi, &W);
    memset(X, 0, 16 * sizeof(float));
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            X[i][j] = W.m[i][j];
        }
        X[i][3] = xi[3 + i];
    }
}

static void mm4(float A[4][4], float B[4][4], float C[4][4])
{
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            float s = 0.0f;
            for (int k = 0; k < 4; k++) {
                s += A[i][k] * B[k][j];
            }
            C[i][j] = s;
        }
    }
}

static double orth_err(const lie_mat3_t *R)
{
    double e = 0.0;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            double s = 0.0;
            for (int k = 0; k < 3; k++) {
                s += (double)R->m[k][i] * (double)R->m[k][j];
            }
            e = maxd(e, fabs(s - (i == j ? 1.0 : 0.0)));
        }
    }
    return e;
}

/* ========================================================================= */
static void test_accuracy_vs_python(void)
{
    printf("\n[1] float32 C və Python double (maksimum mütləq xəta)\n");
    double e_expR = 0, e_expp = 0, e_log = 0, e_logw = 0, e_jl = 0, e_jli = 0;
    for (int n = 0; n < REF_N_TWIST; n++) {
        const ref_twist_t *r = &REF_TWIST[n];
        float              xi[6], out[6];
        lie_se3_t          T;
        lie_mat6_t         J;
        to_f(r->xi, xi, 6);

        lie_se3_exp(xi, &T);
        e_expR = maxd(e_expR, err_R(&T.R, r->R));
        e_expp = maxd(e_expp, err_v(T.p, r->p, 3));

        /* log: girişi double-dan float-a yuvarlaqlaşdırılmış poza */
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                T.R.m[i][j] = (float)r->R[i][j];
            }
            T.p[i] = (float)r->p[i];
        }
        lie_se3_log(&T, out);
        e_log  = maxd(e_log, err_v(out, r->xi, 6));
        e_logw = maxd(e_logw, err_v(out, r->xi, 3));

        lie_se3_jl(xi, &J);
        e_jl = maxd(e_jl, err_m6(&J, r->jl));
        lie_se3_jl_inv(xi, &J);
        e_jli = maxd(e_jli, err_m6(&J, r->jl_inv));
    }
    printf("    exp: R %.1e, p %.1e m   log: ω %.1e rad, ξ %.1e   Jl %.1e   Jl⁻¹ %.1e\n", e_expR, e_expp,
           e_logw, e_log, e_jl, e_jli);
    printf("    (θ: 1e-7 … π−1e-3, Teylor sərhədi θ = 1 daxil; float eps = 6e-8)\n");
    CHECK(e_expR < 5e-7);
    CHECK(e_expp < 5e-7);
    CHECK(e_logw < 2e-6);
    CHECK(e_log < 2e-6);
    CHECK(e_jl < 5e-7);
    CHECK(e_jli < 5e-7);
}

static void test_lie_identities(void)
{
    printf("\n[2] Lie cəbri eynilikləri (float32)\n");
    double e_comm = 0, e_anti = 0, e_jac = 0, e_inv = 0, e_adjr = 0, e_fix = 0;
    for (int n = 0; n < 200; n++) {
        float a[6], b[6], c[6];
        for (int i = 0; i < 6; i++) {
            a[i] = (float)nrand();
            b[i] = (float)nrand();
            c[i] = (float)nrand();
        }
        /* [a, b] = vee(âb̂ − b̂â) */
        float ab[6], ba[6], A[4][4], B[4][4], AB[4][4], BA[4][4];
        lie_se3_bracket(a, b, ab);
        lie_se3_bracket(b, a, ba);
        hat6(a, A);
        hat6(b, B);
        mm4(A, B, AB);
        mm4(B, A, BA);
        const float cm[6] = {AB[2][1] - BA[2][1], AB[0][2] - BA[0][2], AB[1][0] - BA[1][0],
                             AB[0][3] - BA[0][3], AB[1][3] - BA[1][3], AB[2][3] - BA[2][3]};
        for (int i = 0; i < 6; i++) {
            e_comm = maxd(e_comm, fabs((double)(ab[i] - cm[i])));
            e_anti = maxd(e_anti, fabs((double)(ab[i] + ba[i])));
        }
        /* Yakobi: [a,[b,c]] + [b,[c,a]] + [c,[a,b]] = 0 */
        float bc[6], ca[6], t1[6], t2[6], t3[6];
        lie_se3_bracket(b, c, bc);
        lie_se3_bracket(c, a, ca);
        lie_se3_bracket(a, bc, t1);
        lie_se3_bracket(b, ca, t2);
        lie_se3_bracket(c, ab, t3);
        for (int i = 0; i < 6; i++) {
            e_jac = maxd(e_jac, fabs((double)(t1[i] + t2[i] + t3[i])));
        }

        /* θ ∈ (0, 3): Jl·Jl⁻¹ = I,  Jl = Ad(exp ξ)·Jr,  Jl(ξ)·ξ = ξ */
        const float sc = (float)(3.0 * urand()) / sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
        for (int i = 0; i < 3; i++) {
            a[i] *= sc;
        }
        lie_mat6_t Jl, Jli, Jr, Ad;
        lie_se3_t  T;
        lie_se3_jl(a, &Jl);
        lie_se3_jl_inv(a, &Jli);
        lie_se3_jr(a, &Jr);
        lie_se3_exp(a, &T);
        lie_se3_Ad(&T, &Ad);
        for (int i = 0; i < 6; i++) {
            for (int j = 0; j < 6; j++) {
                double p = 0, q = 0;
                for (int k = 0; k < 6; k++) {
                    p += (double)Jl.m[i][k] * Jli.m[k][j];
                    q += (double)Ad.m[i][k] * Jr.m[k][j];
                }
                e_inv  = maxd(e_inv, fabs(p - (i == j)));
                e_adjr = maxd(e_adjr, fabs(q - Jl.m[i][j]));
            }
        }
        float y[6];
        lie_mat6_mul_vec(&Jl, a, y);
        e_fix = maxd(e_fix, err_v(y, (const double[6]){a[0], a[1], a[2], a[3], a[4], a[5]}, 6));
    }
    printf("    [a,b] = âb̂−b̂â: %.1e   [a,b] + [b,a]: %.1e   Yakobi eyniliyi: %.1e\n", e_comm, e_anti, e_jac);
    printf("    Jl·Jl⁻¹ − I: %.1e   Jl − Ad(exp ξ)·Jr: %.1e   Jl(ξ)ξ − ξ: %.1e\n", e_inv, e_adjr, e_fix);
    CHECK(e_comm < 1e-5);
    CHECK(e_anti == 0.0);
    CHECK(e_jac < 1e-5);
    CHECK(e_inv < 1e-5);
    CHECK(e_adjr < 1e-5);
    CHECK(e_fix < 1e-5);
}

static void test_bch(void)
{
    printf("\n[3] BCH: log(exp a · exp b), kommutatorların sırası\n");
    printf("    |ξ|      bch(a,b)   bch(b,a) (səhv sıra)   a+b (kommutatorsuz)\n");
    for (int n = 0; n < REF_N_BCH; n += 4) {
        double e_ok = 0, e_swap = 0, e_sum = 0, mag = 0;
        for (int m = n; m < n + 4; m++) {
            const ref_bch_t *r = &REF_BCH[m];
            float            a[6], b[6], z[6], s[6];
            to_f(r->a, a, 6);
            to_f(r->b, b, 6);
            lie_se3_bch(a, b, z);
            e_ok = maxd(e_ok, err_v(z, r->z, 6));
            lie_se3_bch(b, a, z);
            e_swap = maxd(e_swap, err_v(z, r->z, 6));
            for (int i = 0; i < 6; i++) {
                s[i] = a[i] + b[i];
                mag  = maxd(mag, fabs(r->a[i]));
            }
            e_sum = maxd(e_sum, err_v(s, r->z, 6));
        }
        printf("    %.2f    %.1e    %.1e              %.1e\n", mag, e_ok, e_swap, e_sum);
        CHECK(e_ok < 1e-5);
        CHECK(e_swap > 30.0 * e_ok);
    }
}

static void test_robot_fk_jacobian(void)
{
    printf("\n[4] Robot (%u oynaq): FK və gövdə Yakobianı, Python ilə\n", (unsigned)kin_arm_model.n);
    double e_R = 0, e_p = 0, e_J = 0;
    for (int n = 0; n < REF_N_FK; n++) {
        const ref_fk_t *r = &REF_FK[n];
        float           q[ARM_N_JOINTS];
        lie_se3_t       T;
        kin_jac_t       Jb;
        to_f(r->q, q, ARM_N_JOINTS);
        kin_fk_jacobian_body(&kin_arm_model, q, &T, &Jb);
        e_R = maxd(e_R, err_R(&T.R, r->R));
        e_p = maxd(e_p, err_v(T.p, r->p, 3));
        for (int i = 0; i < 6; i++) {
            for (unsigned j = 0; j < ARM_N_JOINTS; j++) {
                e_J = maxd(e_J, fabs((double)Jb.m[i][j] - r->jb[i][j]));
            }
        }
        lie_se3_t T2;
        kin_fk(&kin_arm_model, q, &T2);
        CHECK(memcmp(&T, &T2, sizeof T) == 0);
    }
    printf("    R %.1e   p %.1e m (%.2f µm)   Jb %.1e\n", e_R, e_p, e_p * 1e6, e_J);
    CHECK(e_R < 2e-6);
    CHECK(e_p < 2e-6);
    CHECK(e_J < 2e-6);
}

static void test_robot_ik(void)
{
    printf("\n[5] IK: həqiqi həll + 0.3 rad küy başlanğıcından, 400 təsadüfi poza\n");
    const kin_chain_t *c = &kin_arm_model;
    kin_ik_cfg_t       cfg;
    kin_ik_default(&cfg);
    int    n_ok = 0, n = 400, hist_it = 0;
    double e_p = 0, e_r = 0;
    for (int k = 0; k < n; k++) {
        float q_true[ARM_N_JOINTS], q[ARM_N_JOINTS];
        for (unsigned i = 0; i < c->n; i++) {
            const double lo = fmax(c->q_min[i], -PI_D), hi = fmin(c->q_max[i], PI_D);
            q_true[i]       = (float)(lo + (hi - lo) * urand());
            q[i]            = q_true[i] + (float)(0.3 * nrand());
        }
        lie_se3_t Tg, T;
        kin_fk(c, q_true, &Tg);
        uint8_t it;
        if (kin_ik(c, &Tg, q, &cfg, &it)) {
            n_ok++;
            hist_it += it;
            kin_fk(c, q, &T);
            lie_se3_t E;
            float     e[6];
            lie_se3_inv(&T, &E);
            lie_se3_mul(&E, &Tg, &E);
            lie_se3_log(&E, e);
            e_r = maxd(e_r, sqrt((double)(e[0] * e[0] + e[1] * e[1] + e[2] * e[2])));
            for (int i = 0; i < 3; i++) {
                e_p = maxd(e_p, fabs((double)(T.p[i] - Tg.p[i])));
            }
        }
    }
    printf("    yığıldı: %d/%d (%.1f%%), orta %.1f iterasiya, xəta: mövqe %.2f µm, bucaq %.1e rad\n", n_ok, n,
           100.0 * n_ok / n, (double)hist_it / n_ok, e_p * 1e6, e_r);
    CHECK(n_ok >= 384); /* Python-dakı kimi: ≥ 96% */
    CHECK(e_p < 1e-5 && e_r < 1e-5);
}

/* ------------------------------------------------------------------------- */
/* Kartezian servo: RK4 ilə inteqrasiya, hədəf T_d(t) = T_d0·exp(t·V_d)       */
enum { LAW_OK, LAW_NO_JL, LAW_WRONG_AD };

static const float K_ROT = 3.0f, K_LIN = 8.0f;
static lie_se3_t   Td0;
static float       Vd[6] = {0.1f, -0.05f, 0.08f, 0.02f, 0.01f, -0.02f};

static void target(double t, lie_se3_t *Td)
{
    float xi[6];
    for (int i = 0; i < 6; i++) {
        xi[i] = (float)t * Vd[i];
    }
    lie_se3_t E;
    lie_se3_exp(xi, &E);
    lie_se3_mul(&Td0, &E, Td);
}

static void law(int which, const float *q, double t, float *qd, float e[6])
{
    const kin_chain_t *c = &kin_arm_model;
    kin_servo_cfg_t    cfg = {K_ROT, K_LIN, 1e-4f};
    lie_se3_t          Td;
    target(t, &Td);
    if (which == LAW_OK) {
        CHECK(kin_servo(c, q, &Td, Vd, &cfg, qd, e) == 1.0f);
        return;
    }
    /* müqayisə üçün səhv variantlar */
    lie_se3_t  T, E, Ei;
    kin_jac_t  Jb;
    lie_mat6_t Jl;
    float      Ke[6], Vb[6], ff[6];
    kin_fk_jacobian_body(c, q, &T, &Jb);
    lie_se3_inv(&T, &E);
    lie_se3_mul(&E, &Td, &E);
    lie_se3_log(&E, e);
    for (int k = 0; k < 6; k++) {
        Ke[k] = (k < 3 ? K_ROT : K_LIN) * e[k];
    }
    if (which == LAW_NO_JL) {
        memcpy(Vb, Ke, sizeof Vb); /* Jl(e) yoxdur */
        lie_se3_Ad_mul(&E, Vd, ff);
    } else {
        lie_se3_jl(e, &Jl);
        lie_mat6_mul_vec(&Jl, Ke, Vb);
        lie_se3_inv(&E, &Ei);
        lie_se3_Ad_mul(&Ei, Vd, ff); /* Ad_E⁻¹: səhv sıra */
    }
    for (int k = 0; k < 6; k++) {
        Vb[k] += ff[k];
    }
    kin_dls(&Jb, c->n, Vb, cfg.lambda, qd);
}

static void run_servo(int which, const float *q0, const float e0[6], double *dev, double *e_end)
{
    const unsigned N = ARM_N_JOINTS;
    const double   h = 1e-3;
    float          q[ARM_N_JOINTS], k1[ARM_N_JOINTS], k2[ARM_N_JOINTS], k3[ARM_N_JOINTS], k4[ARM_N_JOINTS],
        qt[ARM_N_JOINTS], e[6];
    memcpy(q, q0, sizeof q);
    *dev = 0.0;
    for (int s = 0; s <= 1000; s++) {
        const double t = s * h;
        law(which, q, t, k1, e);
        /* düzgün qanunda: e(t) = e0·exp(−K·t), hər komponent ayrıca */
        for (int i = 0; i < 6; i++) {
            const double ex = e0[i] * exp(-(i < 3 ? K_ROT : K_LIN) * t);
            *dev            = maxd(*dev, fabs(e[i] - ex));
        }
        *e_end = sqrt((double)(e[0] * e[0] + e[1] * e[1] + e[2] * e[2] + e[3] * e[3] + e[4] * e[4] + e[5] * e[5]));
        float tmp[6];
        for (unsigned i = 0; i < N; i++) {
            qt[i] = q[i] + (float)(0.5 * h) * k1[i];
        }
        law(which, qt, t + 0.5 * h, k2, tmp);
        for (unsigned i = 0; i < N; i++) {
            qt[i] = q[i] + (float)(0.5 * h) * k2[i];
        }
        law(which, qt, t + 0.5 * h, k3, tmp);
        for (unsigned i = 0; i < N; i++) {
            qt[i] = q[i] + (float)h * k3[i];
        }
        law(which, qt, t + h, k4, tmp);
        for (unsigned i = 0; i < N; i++) {
            q[i] += (float)(h / 6.0) * (k1[i] + 2.0f * k2[i] + 2.0f * k3[i] + k4[i]);
        }
    }
}

static void test_servo(void)
{
    printf("\n[6] Kartezian servo: V_b = Ad_E·V_d + Jl(e)·K·e, k_rot = %.0f, k_lin = %.0f 1/s, hədəf hərəkətdədir\n",
           (double)K_ROT, (double)K_LIN);
    /* singulyarlıqdan uzaq poza (Jb-nin ən kiçik sinqulyar ədədi 0.22) */
    const float q0[ARM_N_JOINTS] = {-0.1f, -0.5f, 0.0f, 1.5f, 0.2f, -0.3f};
    const float e0[6]            = {0.15f, -0.1f, 0.12f, 0.03f, -0.02f, 0.04f};
    lie_se3_t   T0, E;
    kin_fk(&kin_arm_model, q0, &T0);
    lie_se3_exp(e0, &E);
    lie_se3_mul(&T0, &E, &Td0);

    static const char *names[] = {"düzgün (Ad_E, Jl)", "Jl(e) olmadan", "Ad_E⁻¹ (səhv sıra)"};
    double             dev[3], e_end[3];
    for (int w = 0; w < 3; w++) {
        run_servo(w, q0, e0, &dev[w], &e_end[w]);
        printf("    ");
        print_pad(names[w], 21);
        printf(" e(t) − e0·exp(−Kt): maks %.1e    |e(1 s)| = %.1e\n", dev[w], e_end[w]);
    }
    printf("    (|e0|: %.2f rad, %.1f sm; hədəfin sürəti: %.2f rad/s, %.1f sm/s; RK4, h = 1 ms, 1 s)\n",
           sqrt((double)(e0[0] * e0[0] + e0[1] * e0[1] + e0[2] * e0[2])),
           100.0 * sqrt((double)(e0[3] * e0[3] + e0[4] * e0[4] + e0[5] * e0[5])),
           sqrt((double)(Vd[0] * Vd[0] + Vd[1] * Vd[1] + Vd[2] * Vd[2])),
           100.0 * sqrt((double)(Vd[3] * Vd[3] + Vd[4] * Vd[4] + Vd[5] * Vd[5])));
    CHECK(dev[LAW_OK] < 1e-4);
    CHECK(dev[LAW_NO_JL] > 30.0 * dev[LAW_OK]);
    CHECK(dev[LAW_WRONG_AD] > 30.0 * dev[LAW_OK]);
}

/* ------------------------------------------------------------------------- */
static void so3_exp_d(const double w[3], double R[3][3])
{
    const double th = sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
    const double A = sin(th) / th, B = (1.0 - cos(th)) / (th * th);
    const double K[3][3] = {{0, -w[2], w[1]}, {w[2], 0, -w[0]}, {-w[1], w[0], 0}};
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            double k2 = 0;
            for (int k = 0; k < 3; k++) {
                k2 += K[i][k] * K[k][j];
            }
            R[i][j] = (i == j) + A * K[i][j] + B * k2;
        }
    }
}

static double angle_to(const lie_mat3_t *R, const double Rx[3][3])
{
    /* M = Rxᵀ·R, bucaq = atan2(|vee(M − Mᵀ)|/2, (tr M − 1)/2): R ortoqonal olmasa da dayanıqlı */
    double M[3][3];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            M[i][j] = 0;
            for (int k = 0; k < 3; k++) {
                M[i][j] += Rx[k][i] * (double)R->m[k][j];
            }
        }
    }
    const double x = M[2][1] - M[1][2], y = M[0][2] - M[2][0], z = M[1][0] - M[0][1];
    return atan2(0.5 * sqrt(x * x + y * y + z * z), 0.5 * (M[0][0] + M[1][1] + M[2][2] - 1.0));
}

static void test_drift(void)
{
    printf("\n[7] 10⁶ ardıcıl vurma R ← R·exp(ω·dt) (1 kHz-də 17 dəqiqə), float32\n");
    const float  w[3] = {0.3f, -0.2f, 0.5f};
    const float  dt   = 1e-3f;
    const long   N    = 1000000;
    float        step[3];
    lie_mat3_t   E, R1, R2;
    double       Rx[3][3], wt[3];
    for (int i = 0; i < 3; i++) {
        step[i] = w[i] * dt;
        wt[i]   = (double)step[i] * (double)N; /* float addımın dəqiq cəmi */
    }
    lie_so3_exp(step, &E);
    lie_so3_exp((const float[3]){0, 0, 0}, &R1);
    R2 = R1;
    for (long k = 0; k < N; k++) {
        lie_mat3_t t;
        /* R1: normallaşdırmasız; R2: hər addımda normallaşdırma */
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                t.m[i][j] = R1.m[i][0] * E.m[0][j] + R1.m[i][1] * E.m[1][j] + R1.m[i][2] * E.m[2][j];
            }
        }
        R1 = t;
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                t.m[i][j] = R2.m[i][0] * E.m[0][j] + R2.m[i][1] * E.m[1][j] + R2.m[i][2] * E.m[2][j];
            }
        }
        R2 = t;
        lie_so3_normalize(&R2);
    }
    /* Həqiqət: exp(N·step) double-da. E = exp(step)-in float yuvarlaqlaşdırması da xətaya daxildir. */
    so3_exp_d(wt, Rx);
    const double a1 = angle_to(&R1, Rx), a2 = angle_to(&R2, Rx);
    printf("    normallaşdırmasız: |RᵀR − I| = %.1e, bucaq xətası %.1e rad\n", orth_err(&R1), a1);
    printf("    normallaşdırma ilə: |RᵀR − I| = %.1e, bucaq xətası %.1e rad\n", orth_err(&R2), a2);
    printf("    (müqayisə: çıxış encoderi 14 bit = 3.8e-4 rad, CAN protokolu 0.01° = 1.7e-4 rad)\n");
    CHECK(orth_err(&R2) < 1e-6);
}

/* ------------------------------------------------------------------------- */
static double line_dist(const float p[3], const float a[3], const float b[3])
{
    double ab[3], ap[3], L2 = 0, t = 0;
    for (int i = 0; i < 3; i++) {
        ab[i] = (double)b[i] - a[i];
        ap[i] = (double)p[i] - a[i];
        L2 += ab[i] * ab[i];
        t += ap[i] * ab[i];
    }
    t = (L2 > 0) ? t / L2 : 0;
    double d2 = 0;
    for (int i = 0; i < 3; i++) {
        const double r = ap[i] - t * ab[i];
        d2 += r * r;
    }
    return sqrt(d2);
}

static double rot_dist(const lie_mat3_t *A, const lie_mat3_t *B)
{
    double Bd[3][3];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            Bd[i][j] = B->m[i][j];
        }
    }
    return angle_to(A, Bd);
}

static double pos_dist(const float a[3], const float b[3])
{
    const double x = (double)a[0] - b[0], y = (double)a[1] - b[1], z = (double)a[2] - b[2];
    return sqrt(x * x + y * y + z * z);
}

static double qd_ratio(const cart_t *C)
{
    double r = 0;
    for (unsigned i = 0; i < C->chain->n; i++) {
        r = maxd(r, fabs((double)C->qd[i]) / C->chain->qd_max[i]);
    }
    return r;
}

static void test_cart_program(void)
{
    printf("\n[8] Kartezian hərəkət (cart.c): demo proqramı, dt = 2 ms, ev pozasından (q = 0)\n");
    printf("    yoldan meyl = FK(q_komanda)-nın ideal yoldan fərqi (düz xətt / yerində fırlanma / geodezik)\n");
    printf("    ");
    print_pad("seqment", 25);
    printf("%7s %14s %9s %9s %16s\n", "müddət", "meyl: mövqe", "bucaq", "q̇/q̇maks", "son xəta");
    cart_t     C;
    cart_cfg_t cfg;
    cart_default_config(&cfg);
    const float q0[ARM_N_JOINTS] = {0};
    cart_init(&C, &kin_arm_model, &cfg, q0);
    const lie_se3_t H = C.Td;
    cart_wp_t       wp[CART_PROG_N];
    cart_program(&H, wp);

    lie_se3_t prev  = H;
    double    t_all = 0;
    for (int w = 0; w < CART_PROG_N; w++) {
        CHECK(cart_move_to(&C, &wp[w].T));
        const float planned = C.dur;
        double      dev_p = 0, dev_r = 0, qr = 0;
        int         n     = 0;
        while (C.state == CART_MOVING && n < 20000) {
            cart_step(&C);
            n++;
            lie_se3_t T;
            kin_fk(C.chain, C.q, &T);
            if (wp[w].kind == CART_WP_LINE) {
                dev_p = maxd(dev_p, line_dist(T.p, prev.p, wp[w].T.p));
                dev_r = maxd(dev_r, rot_dist(&T.R, &prev.R));
            } else if (wp[w].kind == CART_WP_ROT) {
                dev_p = maxd(dev_p, pos_dist(T.p, prev.p));
                dev_r = maxd(dev_r, (double)norm3f(C.e)); /* fırlanma: geodezikdən */
            } else {
                dev_p = maxd(dev_p, (double)norm3f(&C.e[3]));
                dev_r = maxd(dev_r, (double)norm3f(C.e));
            }
            qr = maxd(qr, qd_ratio(&C));
        }
        for (int k = 0; k < 150; k++) { /* 0.3 s saxla */
            cart_step(&C);
        }
        lie_se3_t T;
        kin_fk(C.chain, C.q, &T);
        const double fe_p = pos_dist(T.p, wp[w].T.p), fe_r = rot_dist(&T.R, &wp[w].T.R);
        t_all += n * (double)cfg.dt;
        printf("    ");
        print_pad(wp[w].name, 25);
        printf("%5.2f s %11.2f µm %9.1e %9.2f %8.2f µm %.0e\n", n * (double)cfg.dt, dev_p * 1e6, dev_r, qr, fe_p * 1e6,
               fe_r);
        CHECK(C.state == CART_IDLE && (C.flags & ~CART_F_VEL_LIMIT) == 0u);
        CHECK(fabs(n * (double)cfg.dt - planned) < 2.5 * (double)cfg.dt); /* yavaşıma olmadı */
        CHECK(dev_p < 20e-6 && dev_r < 1e-4);
        CHECK(fe_p < 5e-6 && fe_r < 1e-5);
        CHECK(qr <= 1.0);
        prev = wp[w].T;
    }
    printf("    cəmi %.1f s hərəkət\n", t_all);
}

static void test_cart_guards(void)
{
    printf("\n[9] cart: dayanma, rədd, limitlər, xəta\n");
    cart_cfg_t cfg;
    cart_default_config(&cfg);
    const float q0[ARM_N_JOINTS] = {0};
    cart_t      C;
    cart_init(&C, &kin_arm_model, &cfg, q0);
    const lie_se3_t H = C.Td;
    cart_wp_t       wp[CART_PROG_N];
    cart_program(&H, wp);

    /* (a) məşğulkən yeni hədəf rədd edilir; yol ortasında cart_stop: sürət kəsilmir, TCP xətt üzərində qalır */
    CHECK(cart_move_to(&C, &wp[0].T));
    for (int k = 0; k < 150; k++) {
        cart_step(&C);
    }
    CHECK(!cart_move_to(&C, &wp[1].T));
    float qd_prev[ARM_N_JOINTS];
    memcpy(qd_prev, C.qd, sizeof qd_prev);
    const float sd_at_stop = C.sd;
    cart_stop(&C);
    CHECK(C.state == CART_STOPPING);
    double acc = 0, dev = 0;
    int    n   = 0;
    while (C.state == CART_STOPPING && n < 1000) {
        cart_step(&C);
        n++;
        for (unsigned i = 0; i < ARM_N_JOINTS; i++) {
            acc        = maxd(acc, fabs((double)(C.qd[i] - qd_prev[i])) / (double)cfg.dt);
            qd_prev[i] = C.qd[i];
        }
        lie_se3_t T;
        kin_fk(C.chain, C.q, &T);
        dev = maxd(dev, line_dist(T.p, H.p, wp[0].T.p));
    }
    lie_se3_t T;
    kin_fk(C.chain, C.q, &T);
    printf("    (a) dayanma: %.0f ms-də (yol sürəti %.2f 1/s idi), maks oynaq təcili %.1f rad/s², xətdən meyl %.2f µm,\n"
           "        dayandığı yer: %.1f sm enib (hədəf 15 sm)\n",
           n * (double)cfg.dt * 1e3, (double)sd_at_stop, acc, dev * 1e6, (H.p[2] - T.p[2]) * 100.0);
    CHECK(C.state == CART_IDLE);
    CHECK(acc < 10.0 && dev < 20e-6);
    CHECK(T.p[2] < H.p[2] - 0.01f && T.p[2] > wp[0].T.p[2]);

    /* (b) çatılmaz hədəf */
    lie_se3_t far = H;
    far.p[0]      = 1.5f;
    CHECK(!cart_move_to(&C, &far));
    CHECK((C.flags & CART_F_UNREACHABLE) && C.state == CART_IDLE);
    printf("    (b) çatılmaz hədəf (x = 1.5 m): rədd edildi, CART_F_UNREACHABLE\n");

    /* (c) oynaq sürəti limiti: yol eyni qalır, vaxt uzanır */
    kin_chain_t slow = kin_arm_model;
    for (unsigned i = 0; i < slow.n; i++) {
        slow.qd_max[i] = 0.25f;
    }
    cart_init(&C, &slow, &cfg, q0);
    CHECK(cart_move_to(&C, &wp[0].T));
    const float planned = C.dur;
    double      qr = 0;
    dev            = 0;
    n              = 0;
    while (C.state == CART_MOVING && n < 20000) {
        cart_step(&C);
        n++;
        kin_fk(C.chain, C.q, &T);
        dev = maxd(dev, line_dist(T.p, H.p, wp[0].T.p));
        qr  = maxd(qr, qd_ratio(&C));
    }
    printf("    (c) q̇_maks = 0.25 rad/s: planlaşdırılan %.2f s, faktiki %.2f s, q̇/q̇maks ≤ %.3f, xətdən meyl %.2f µm\n",
           (double)planned, n * (double)cfg.dt, qr, dev * 1e6);
    CHECK(C.flags & CART_F_VEL_LIMIT);
    CHECK(n * (double)cfg.dt > 1.2 * (double)planned);
    CHECK(qr <= 1.0 + 1e-6 && dev < 20e-6);

    /* (d) hərəkət zamanı oynaq limiti (limiti hərəkət başlayandan sonra daraldırıq) */
    kin_chain_t lim = kin_arm_model;
    cart_init(&C, &lim, &cfg, q0);
    CHECK(cart_move_to(&C, &wp[0].T));
    for (int k = 0; k < 50; k++) {
        cart_step(&C);
    }
    unsigned jmax = 0;
    for (unsigned i = 1; i < lim.n; i++) {
        if (fabsf(C.qd[i]) > fabsf(C.qd[jmax])) {
            jmax = i;
        }
    }
    if (C.qd[jmax] > 0) {
        lim.q_max[jmax] = C.q[jmax] + 0.01f;
    } else {
        lim.q_min[jmax] = C.q[jmax] - 0.01f;
    }
    n = 0;
    while (C.state == CART_MOVING && n < 20000) {
        cart_step(&C);
        n++;
    }
    const float q_hold = C.q[jmax];
    cart_step(&C);
    printf("    (d) J%u limitinə dirəndi: %.0f ms sonra CART_FAULT + CART_F_JOINT_LIMIT, q limitdə qaldı\n", jmax + 1,
           n * (double)cfg.dt * 1e3);
    CHECK(C.state == CART_FAULT && (C.flags & CART_F_JOINT_LIMIT));
    CHECK(C.q[jmax] >= lim.q_min[jmax] && C.q[jmax] <= lim.q_max[jmax] && C.q[jmax] == q_hold);
    CHECK(!cart_move_to(&C, &wp[1].T));
    cart_reset(&C, C.q);
    CHECK(C.state == CART_IDLE && C.flags == 0u);

    /* (e) alət yoldan çıxdı (məs. singulyarlıq): komanda edilən q-nu süni pozuruq */
    cart_init(&C, &kin_arm_model, &cfg, q0);
    CHECK(cart_move_to(&C, &wp[0].T));
    for (int k = 0; k < 50; k++) {
        cart_step(&C);
    }
    C.q[1] += 0.05f; /* ~2 sm sıçrayış */
    cart_step(&C);
    printf("    (e) istinaddan 5 mm-dən çox kənarlaşma: CART_FAULT + CART_F_TRACKING\n");
    CHECK(C.state == CART_FAULT && (C.flags & CART_F_TRACKING));

    /* (f) alət çərçivəsində nisbi hərəkət: 5 sm alətin X oxu boyunca (aşağı) + 30° onun ətrafında */
    cart_init(&C, &kin_arm_model, &cfg, q0);
    const float rel[6] = {0.523598776f, 0.0f, 0.0f, 0.05f, 0.0f, 0.0f};
    CHECK(cart_move_rel(&C, rel));
    while (C.state == CART_MOVING) {
        cart_step(&C);
    }
    for (int k = 0; k < 150; k++) {
        cart_step(&C);
    }
    lie_se3_t G, E;
    lie_se3_exp(rel, &E);
    lie_se3_mul(&H, &E, &G);
    kin_fk(C.chain, C.q, &T);
    printf("    (f) nisbi hərəkət (alət X: 5 sm + 30°): son xəta %.2f µm, %.0e rad; TCP %.1f sm endi\n",
           pos_dist(T.p, G.p) * 1e6, rot_dist(&T.R, &G.R), (H.p[2] - T.p[2]) * 100.0);
    CHECK(pos_dist(T.p, G.p) < 5e-6 && rot_dist(&T.R, &G.R) < 1e-5);
    CHECK(fabs((double)(H.p[2] - T.p[2]) - 0.05) < 1e-5);
}

int main(void)
{
    printf("test_kin: firmware/kin (float32) — Lie qrupları, kommutatorlar, Yakobianlar\n");
    test_accuracy_vs_python();
    test_lie_identities();
    test_bch();
    test_robot_fk_jacobian();
    test_robot_ik();
    test_servo();
    test_drift();
    test_cart_program();
    test_cart_guards();
    printf("\n%d keçdi, %d uğursuz\n", n_pass, n_fail);
    return n_fail ? 1 : 0;
}
