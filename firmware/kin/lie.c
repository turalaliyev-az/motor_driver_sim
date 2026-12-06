/*
 * lie.c — bax: lie.h
 */
#include "lie.h"

#include <math.h>
#include <string.h>

/* Bu bucaqdan kiçikdə əmsallar Teylor sırası ilə hesablanır (5 hədd).
 * θ = 1-də sıranın kəsilmə xətası < 1e-9, qapalı düsturun ixtisar xətası ~1e-7. */
#define LIE_SMALL 1.0f
/* sinθ/θ və (1−cosθ)/θ² üçün: bunlarda ixtisar yoxdur, sıra yalnız 0/0-dan qaçmaq üçündür */
#define LIE_TINY 1e-4f

/* Σ cₖ·θ²ᵏ, k = 0..4 */
static const float SER_C[5]  = {1.0f / 6.0f, -1.0f / 120.0f, 1.0f / 5040.0f, -1.0f / 362880.0f,
                                1.0f / 39916800.0f};                       /* (θ−sinθ)/θ³              */
static const float SER_C2[5] = {1.0f / 24.0f, -1.0f / 720.0f, 1.0f / 40320.0f, -1.0f / 3628800.0f,
                                1.0f / 479001600.0f};                      /* (θ²+2cosθ−2)/(2θ⁴)       */
static const float SER_C3[5] = {1.0f / 120.0f, -1.0f / 2520.0f, 1.0f / 120960.0f, -1.0f / 9979200.0f,
                                1.0f / 1245404160.0f};                     /* (2θ−3sinθ+θcosθ)/(2θ⁵)   */
static const float SER_D[5]  = {1.0f / 12.0f, 1.0f / 720.0f, 1.0f / 30240.0f, 1.0f / 1209600.0f,
                                1.0f / 47900160.0f};                       /* (1−(θ/2)ctg(θ/2))/θ²      */

static float poly5(float t2, const float c[5])
{
    return c[0] + t2 * (c[1] + t2 * (c[2] + t2 * (c[3] + t2 * c[4])));
}

static float norm3(const float v[3])
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static float dot3(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static void cross3(const float a[3], const float b[3], float out[3])
{
    const float x = a[1] * b[2] - a[2] * b[1];
    const float y = a[2] * b[0] - a[0] * b[2];
    const float z = a[0] * b[1] - a[1] * b[0];
    out[0] = x;
    out[1] = y;
    out[2] = z;
}

/* ---- əmsallar ---- */

/* A = sinθ/θ, B = (1−cosθ)/θ² = 2·sin²(θ/2)/θ² (ixtisarsız yazılış) */
static void coeff_ab(float th, float *A, float *B)
{
    if (th < LIE_TINY) {
        const float t2 = th * th;
        *A = 1.0f - t2 / 6.0f;
        *B = 0.5f - t2 / 24.0f;
        return;
    }
    const float sh = sinf(0.5f * th) / th;
    *A = sinf(th) / th;
    *B = 2.0f * sh * sh;
}

static float coeff_c(float th)
{
    if (th < LIE_SMALL) {
        return poly5(th * th, SER_C);
    }
    return (th - sinf(th)) / (th * th * th);
}

static float coeff_d(float th)
{
    if (th < LIE_SMALL) {
        return poly5(th * th, SER_D);
    }
    const float h = 0.5f * th;
    return (1.0f - h * cosf(h) / sinf(h)) / (th * th);
}

static void coeff_q(float th, float *c1, float *c2, float *c3)
{
    if (th < LIE_SMALL) {
        const float t2 = th * th;
        *c1 = poly5(t2, SER_C);
        *c2 = poly5(t2, SER_C2);
        *c3 = poly5(t2, SER_C3);
        return;
    }
    const float s = sinf(th), c = cosf(th);
    const float t2 = th * th;
    *c1 = (th - s) / (t2 * th);
    *c2 = (t2 + 2.0f * c - 2.0f) / (2.0f * t2 * t2);
    *c3 = (2.0f * th - 3.0f * s + th * c) / (2.0f * t2 * t2 * th);
}

/* ---- 3×3 köməkçilər ---- */

static void m3_eye(lie_mat3_t *A)
{
    memset(A, 0, sizeof *A);
    A->m[0][0] = 1.0f;
    A->m[1][1] = 1.0f;
    A->m[2][2] = 1.0f;
}

static void m3_mul(const lie_mat3_t *A, const lie_mat3_t *B, lie_mat3_t *C)
{
    lie_mat3_t t;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            t.m[i][j] = A->m[i][0] * B->m[0][j] + A->m[i][1] * B->m[1][j] + A->m[i][2] * B->m[2][j];
        }
    }
    *C = t;
}

static void m3_vec(const lie_mat3_t *A, const float x[3], float y[3])
{
    float t[3];
    for (int i = 0; i < 3; i++) {
        t[i] = A->m[i][0] * x[0] + A->m[i][1] * x[1] + A->m[i][2] * x[2];
    }
    y[0] = t[0];
    y[1] = t[1];
    y[2] = t[2];
}

/* I + a·K + b·K² */
static void m3_poly(const lie_mat3_t *K, const lie_mat3_t *K2, float a, float b, lie_mat3_t *out)
{
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            out->m[i][j] = ((i == j) ? 1.0f : 0.0f) + a * K->m[i][j] + b * K2->m[i][j];
        }
    }
}

/* ---- so(3) / SO(3) ---- */

void lie_hat3(const float w[3], lie_mat3_t *W)
{
    const float x = w[0], y = w[1], z = w[2];
    W->m[0][0] = 0.0f;
    W->m[0][1] = -z;
    W->m[0][2] = y;
    W->m[1][0] = z;
    W->m[1][1] = 0.0f;
    W->m[1][2] = -x;
    W->m[2][0] = -y;
    W->m[2][1] = x;
    W->m[2][2] = 0.0f;
}

void lie_so3_exp(const float phi[3], lie_mat3_t *R)
{
    float      A, B;
    lie_mat3_t K, K2;
    coeff_ab(norm3(phi), &A, &B);
    lie_hat3(phi, &K);
    m3_mul(&K, &K, &K2);
    m3_poly(&K, &K2, A, B, R);
}

void lie_so3_log(const lie_mat3_t *Rm, float phi[3])
{
    /* Shepperd: ən böyük diaqonal elementdən başla (həmişə dayanıqlı). q = (w, x, y, z), w ≥ 0. */
    const float(*R)[3] = (const float(*)[3])Rm->m;
    const float tr     = R[0][0] + R[1][1] + R[2][2];
    float       q[4];
    if (tr > 0.0f) {
        const float s = 2.0f * sqrtf(tr + 1.0f);
        q[0]          = 0.25f * s;
        q[1]          = (R[2][1] - R[1][2]) / s;
        q[2]          = (R[0][2] - R[2][0]) / s;
        q[3]          = (R[1][0] - R[0][1]) / s;
    } else {
        int i = 0;
        if (R[1][1] > R[0][0]) {
            i = 1;
        }
        if (R[2][2] > R[i][i]) {
            i = 2;
        }
        const int   j = (i + 1) % 3, k = (i + 2) % 3;
        const float s = 2.0f * sqrtf(1.0f + R[i][i] - R[j][j] - R[k][k]);
        q[0]          = (R[k][j] - R[j][k]) / s;
        q[1 + i]      = 0.25f * s;
        q[1 + j]      = (R[j][i] + R[i][j]) / s;
        q[1 + k]      = (R[k][i] + R[i][k]) / s;
    }
    if (q[0] < 0.0f) {
        q[0] = -q[0];
        q[1] = -q[1];
        q[2] = -q[2];
        q[3] = -q[3];
    }
    const float n = norm3(&q[1]);
    /* θ = 2·atan2(n, w) ∈ [0, π];  φ = θ·q_v/n. n → 0-da θ/n → 2/w. */
    const float f = (n < 1e-7f) ? 2.0f / q[0] : 2.0f * atan2f(n, q[0]) / n;
    phi[0]        = f * q[1];
    phi[1]        = f * q[2];
    phi[2]        = f * q[3];
}

void lie_so3_jl(const float phi[3], lie_mat3_t *J)
{
    const float th = norm3(phi);
    float       A, B;
    lie_mat3_t  K, K2;
    coeff_ab(th, &A, &B);
    lie_hat3(phi, &K);
    m3_mul(&K, &K, &K2);
    m3_poly(&K, &K2, B, coeff_c(th), J);
}

void lie_so3_jr(const float phi[3], lie_mat3_t *J)
{
    const float m[3] = {-phi[0], -phi[1], -phi[2]};
    lie_so3_jl(m, J);
}

void lie_so3_jl_inv(const float phi[3], lie_mat3_t *J)
{
    lie_mat3_t K, K2;
    lie_hat3(phi, &K);
    m3_mul(&K, &K, &K2);
    m3_poly(&K, &K2, -0.5f, coeff_d(norm3(phi)), J);
}

void lie_so3_jr_inv(const float phi[3], lie_mat3_t *J)
{
    const float m[3] = {-phi[0], -phi[1], -phi[2]};
    lie_so3_jl_inv(m, J);
}

void lie_so3_normalize(lie_mat3_t *R)
{
    /* Sütunlar x, y: ortoqonallıq xətası e = x·y iki sütun arasında yarı-yarıya bölünür,
     * z = x × y, sonra hər sütun vahid uzunluğa gətirilir. */
    float x[3], y[3], z[3];
    for (int i = 0; i < 3; i++) {
        x[i] = R->m[i][0];
        y[i] = R->m[i][1];
    }
    const float e = 0.5f * dot3(x, y);
    float       xn[3], yn[3];
    for (int i = 0; i < 3; i++) {
        xn[i] = x[i] - e * y[i];
        yn[i] = y[i] - e * x[i];
    }
    cross3(xn, yn, z);
    const float sx = 1.0f / norm3(xn), sy = 1.0f / norm3(yn), sz = 1.0f / norm3(z);
    for (int i = 0; i < 3; i++) {
        R->m[i][0] = xn[i] * sx;
        R->m[i][1] = yn[i] * sy;
        R->m[i][2] = z[i] * sz;
    }
}

/* ---- se(3) / SE(3) ---- */

void lie_se3_identity(lie_se3_t *T)
{
    m3_eye(&T->R);
    T->p[0] = 0.0f;
    T->p[1] = 0.0f;
    T->p[2] = 0.0f;
}

void lie_se3_mul(const lie_se3_t *A, const lie_se3_t *B, lie_se3_t *C)
{
    lie_se3_t t;
    m3_mul(&A->R, &B->R, &t.R);
    m3_vec(&A->R, B->p, t.p);
    t.p[0] += A->p[0];
    t.p[1] += A->p[1];
    t.p[2] += A->p[2];
    *C = t;
}

void lie_se3_inv(const lie_se3_t *T, lie_se3_t *Ti)
{
    lie_se3_t t;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            t.R.m[i][j] = T->R.m[j][i];
        }
    }
    m3_vec(&t.R, T->p, t.p);
    t.p[0] = -t.p[0];
    t.p[1] = -t.p[1];
    t.p[2] = -t.p[2];
    *Ti = t;
}

void lie_se3_exp(const float xi[6], lie_se3_t *T)
{
    const float th = norm3(xi);
    float       A, B;
    lie_mat3_t  K, K2, V;
    float       p[3];
    coeff_ab(th, &A, &B);
    lie_hat3(xi, &K);
    m3_mul(&K, &K, &K2);
    m3_poly(&K, &K2, B, coeff_c(th), &V); /* V = Jl(ω) */
    m3_vec(&V, &xi[3], p);
    m3_poly(&K, &K2, A, B, &T->R);
    T->p[0] = p[0];
    T->p[1] = p[1];
    T->p[2] = p[2];
}

void lie_se3_log(const lie_se3_t *T, float xi[6])
{
    float      phi[3], v[3];
    lie_mat3_t Vi;
    lie_so3_log(&T->R, phi);
    lie_so3_jl_inv(phi, &Vi);
    m3_vec(&Vi, T->p, v);
    xi[0] = phi[0];
    xi[1] = phi[1];
    xi[2] = phi[2];
    xi[3] = v[0];
    xi[4] = v[1];
    xi[5] = v[2];
}

void lie_se3_normalize(lie_se3_t *T)
{
    lie_so3_normalize(&T->R);
}

void lie_se3_Ad(const lie_se3_t *T, lie_mat6_t *Ad)
{
    lie_mat3_t P, PR;
    lie_hat3(T->p, &P);
    m3_mul(&P, &T->R, &PR);
    memset(Ad, 0, sizeof *Ad);
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            Ad->m[i][j]         = T->R.m[i][j];
            Ad->m[i + 3][j + 3] = T->R.m[i][j];
            Ad->m[i + 3][j]     = PR.m[i][j];
        }
    }
}

void lie_se3_Ad_mul(const lie_se3_t *T, const float xi[6], float out[6])
{
    float w[3], v[3], pw[3];
    m3_vec(&T->R, xi, w);
    m3_vec(&T->R, &xi[3], v);
    cross3(T->p, w, pw);
    out[0] = w[0];
    out[1] = w[1];
    out[2] = w[2];
    out[3] = pw[0] + v[0];
    out[4] = pw[1] + v[1];
    out[5] = pw[2] + v[2];
}

void lie_se3_ad(const float xi[6], lie_mat6_t *a)
{
    lie_mat3_t W, V;
    lie_hat3(xi, &W);
    lie_hat3(&xi[3], &V);
    memset(a, 0, sizeof *a);
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            a->m[i][j]         = W.m[i][j];
            a->m[i + 3][j + 3] = W.m[i][j];
            a->m[i + 3][j]     = V.m[i][j];
        }
    }
}

void lie_se3_bracket(const float a[6], const float b[6], float out[6])
{
    float w[3], t1[3], t2[3];
    cross3(a, b, w);          /* ω_a × ω_b             */
    cross3(a, &b[3], t1);     /* ω_a × v_b             */
    cross3(&a[3], b, t2);     /* v_a × ω_b             */
    out[0] = w[0];
    out[1] = w[1];
    out[2] = w[2];
    out[3] = t1[0] + t2[0];
    out[4] = t1[1] + t2[1];
    out[5] = t1[2] + t2[2];
}

/* SE(3) sol Yakobianının sol-aşağı bloku (Barfoot, (ω, v) qaydasına çevrilib):
 * Q = ½V + c1(WV + VW + WVW) + c2(W²V + VW² − 3WVW) + c3(WVW² + W²VW),  W = ω̂, V = v̂ */
static void q_block(const float xi[6], lie_mat3_t *Q)
{
    float      c1, c2, c3;
    lie_mat3_t W, V, WV, VW, WVW, WWV, VWW, WVWW, WWVW;
    coeff_q(norm3(xi), &c1, &c2, &c3);
    lie_hat3(xi, &W);
    lie_hat3(&xi[3], &V);
    m3_mul(&W, &V, &WV);
    m3_mul(&V, &W, &VW);
    m3_mul(&WV, &W, &WVW);
    m3_mul(&W, &WV, &WWV);
    m3_mul(&VW, &W, &VWW);
    m3_mul(&WVW, &W, &WVWW);
    m3_mul(&W, &WVW, &WWVW);
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            Q->m[i][j] = 0.5f * V.m[i][j] + c1 * (WV.m[i][j] + VW.m[i][j] + WVW.m[i][j]) +
                         c2 * (WWV.m[i][j] + VWW.m[i][j] - 3.0f * WVW.m[i][j]) +
                         c3 * (WVWW.m[i][j] + WWVW.m[i][j]);
        }
    }
}

static void block6(const lie_mat3_t *D, const lie_mat3_t *L, lie_mat6_t *J)
{
    /* [[D, 0], [L, D]] */
    memset(J, 0, sizeof *J);
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            J->m[i][j]         = D->m[i][j];
            J->m[i + 3][j + 3] = D->m[i][j];
            J->m[i + 3][j]     = L->m[i][j];
        }
    }
}

void lie_se3_jl(const float xi[6], lie_mat6_t *J)
{
    lie_mat3_t Jw, Q;
    lie_so3_jl(xi, &Jw);
    q_block(xi, &Q);
    block6(&Jw, &Q, J);
}

void lie_se3_jr(const float xi[6], lie_mat6_t *J)
{
    const float m[6] = {-xi[0], -xi[1], -xi[2], -xi[3], -xi[4], -xi[5]};
    lie_se3_jl(m, J);
}

void lie_se3_jl_inv(const float xi[6], lie_mat6_t *J)
{
    /* [[Jl⁻¹, 0], [−Jl⁻¹·Q·Jl⁻¹, Jl⁻¹]] — 6×6 tərsləmə olmadan */
    lie_mat3_t Ji, Q, L;
    lie_so3_jl_inv(xi, &Ji);
    q_block(xi, &Q);
    m3_mul(&Ji, &Q, &L);
    m3_mul(&L, &Ji, &L);
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            L.m[i][j] = -L.m[i][j];
        }
    }
    block6(&Ji, &L, J);
}

void lie_se3_jr_inv(const float xi[6], lie_mat6_t *J)
{
    const float m[6] = {-xi[0], -xi[1], -xi[2], -xi[3], -xi[4], -xi[5]};
    lie_se3_jl_inv(m, J);
}

void lie_se3_bch(const float a[6], const float b[6], float out[6])
{
    /* Sıra vacibdir: [a,b] = −[b,a]. a soldakı vuruqdur: exp(a)·exp(b). */
    float ab[6], aab[6], bab[6], baab[6];
    lie_se3_bracket(a, b, ab);
    lie_se3_bracket(a, ab, aab);
    lie_se3_bracket(b, ab, bab);
    lie_se3_bracket(b, aab, baab);
    for (int i = 0; i < 6; i++) {
        out[i] = a[i] + b[i] + 0.5f * ab[i] + (aab[i] - bab[i]) / 12.0f - baab[i] / 24.0f;
    }
}

void lie_se3_interp(const lie_se3_t *T0, const lie_se3_t *T1, float s, lie_se3_t *T)
{
    lie_se3_t D;
    float     xi[6];
    lie_se3_inv(T0, &D);
    lie_se3_mul(&D, T1, &D);
    lie_se3_log(&D, xi);
    for (int i = 0; i < 6; i++) {
        xi[i] *= s;
    }
    lie_se3_exp(xi, &D);
    lie_se3_mul(T0, &D, T);
}

void lie_mat6_mul_vec(const lie_mat6_t *A, const float x[6], float y[6])
{
    float t[6];
    for (int i = 0; i < 6; i++) {
        float s = 0.0f;
        for (int j = 0; j < 6; j++) {
            s += A->m[i][j] * x[j];
        }
        t[i] = s;
    }
    memcpy(y, t, sizeof t);
}
