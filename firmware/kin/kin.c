/*
 * kin.c — bax: kin.h
 */
#include "kin.h"

#include <math.h>
#include <string.h>

static float clip(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

void kin_fk(const kin_chain_t *c, const float *q, lie_se3_t *T)
{
    lie_se3_t acc, E;
    float     xi[6];
    lie_se3_identity(&acc);
    for (unsigned i = 0u; i < c->n; i++) {
        for (int k = 0; k < 6; k++) {
            xi[k] = c->S[i][k] * q[i];
        }
        lie_se3_exp(xi, &E);
        lie_se3_mul(&acc, &E, &acc);
    }
    lie_se3_mul(&acc, &c->M, T);
}

void kin_fk_jacobian_space(const kin_chain_t *c, const float *q, lie_se3_t *T, kin_jac_t *Js)
{
    lie_se3_t acc, E;
    float     xi[6], col[6];
    memset(Js, 0, sizeof *Js);
    lie_se3_identity(&acc);
    for (unsigned i = 0u; i < c->n; i++) {
        /* sütun i: oynaq i-nin oxu, özündən əvvəlki oynaqların hərəkəti ilə köçürülmüş */
        lie_se3_Ad_mul(&acc, c->S[i], col);
        for (int k = 0; k < 6; k++) {
            Js->m[k][i] = col[k];
            xi[k]       = c->S[i][k] * q[i];
        }
        lie_se3_exp(xi, &E);
        lie_se3_mul(&acc, &E, &acc);
    }
    lie_se3_mul(&acc, &c->M, T);
}

void kin_fk_jacobian_body(const kin_chain_t *c, const float *q, lie_se3_t *T, kin_jac_t *Jb)
{
    lie_se3_t Ti;
    float     col[6];
    kin_fk_jacobian_space(c, q, T, Jb);
    lie_se3_inv(T, &Ti);
    for (unsigned i = 0u; i < c->n; i++) {
        for (int k = 0; k < 6; k++) {
            col[k] = Jb->m[k][i];
        }
        lie_se3_Ad_mul(&Ti, col, col);
        for (int k = 0; k < 6; k++) {
            Jb->m[k][i] = col[k];
        }
    }
}

bool kin_dls(const kin_jac_t *J, uint8_t n, const float V[6], float lambda, float *dq)
{
    /* A = JJᵀ + λ²I (simmetrik, müsbət müəyyən) -> Xoleski A = LLᵀ */
    float L[6][6];
    float y[6];
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j <= i; j++) {
            float s = (i == j) ? lambda * lambda : 0.0f;
            for (unsigned k = 0u; k < n; k++) {
                s += J->m[i][k] * J->m[j][k];
            }
            for (int k = 0; k < j; k++) {
                s -= L[i][k] * L[j][k];
            }
            if (i == j) {
                if (!(s > 0.0f)) { /* NaN-ı da tutur */
                    for (unsigned k = 0u; k < n; k++) {
                        dq[k] = 0.0f;
                    }
                    return false;
                }
                L[i][i] = sqrtf(s);
            } else {
                L[i][j] = s / L[j][j];
            }
        }
    }
    /* L·y = V, Lᵀ·y = y */
    for (int i = 0; i < 6; i++) {
        float s = V[i];
        for (int k = 0; k < i; k++) {
            s -= L[i][k] * y[k];
        }
        y[i] = s / L[i][i];
    }
    for (int i = 5; i >= 0; i--) {
        float s = y[i];
        for (int k = i + 1; k < 6; k++) {
            s -= L[k][i] * y[k];
        }
        y[i] = s / L[i][i];
    }
    for (unsigned k = 0u; k < n; k++) {
        float s = 0.0f;
        for (int i = 0; i < 6; i++) {
            s += J->m[i][k] * y[i];
        }
        dq[k] = s;
    }
    return true;
}

void kin_ik_default(kin_ik_cfg_t *cfg)
{
    cfg->tol_p    = 1e-5f;
    cfg->tol_r    = 1e-5f;
    cfg->lambda   = 1e-3f;
    cfg->step_max = 0.5f;
    cfg->max_iter = 100u;
}

/* T⁻¹·T_g-nin loqarifmi və iki xəta normu */
static void pose_err(const lie_se3_t *T, const lie_se3_t *Tg, float e[6], float *e_p, float *e_r)
{
    lie_se3_t E;
    lie_se3_inv(T, &E);
    lie_se3_mul(&E, Tg, &E);
    lie_se3_log(&E, e);
    const float dx = T->p[0] - Tg->p[0], dy = T->p[1] - Tg->p[1], dz = T->p[2] - Tg->p[2];
    *e_p = sqrtf(dx * dx + dy * dy + dz * dz);
    *e_r = sqrtf(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]);
}

bool kin_ik(const kin_chain_t *c, const lie_se3_t *T_goal, float *q, const kin_ik_cfg_t *cfg, uint8_t *iters)
{
    lie_se3_t T;
    kin_jac_t Jb;
    float     e[6], dq[KIN_MAX_J], e_p, e_r;
    float     best  = INFINITY;
    unsigned  stall = 0u;
    uint8_t   it;

    for (unsigned i = 0u; i < c->n; i++) {
        q[i] = clip(q[i], c->q_min[i], c->q_max[i]);
    }
    for (it = 0u; it < cfg->max_iter; it++) {
        kin_fk_jacobian_body(c, q, &T, &Jb);
        pose_err(&T, T_goal, e, &e_p, &e_r);
        if (e_r < cfg->tol_r && e_p < cfg->tol_p) {
            if (iters != NULL) {
                *iters = it;
            }
            return true;
        }
        /* limitə dirənib irəliləmirsə dayan: başqa başlanğıc nöqtəsi lazımdır */
        const float err = e_p + 0.1f * e_r;
        if (err < 0.95f * best) {
            best  = err;
            stall = 0u;
        } else if (++stall > 20u) {
            break;
        }
        if (!kin_dls(&Jb, c->n, e, cfg->lambda, dq)) {
            break;
        }
        float m = 0.0f;
        for (unsigned i = 0u; i < c->n; i++) {
            m = fmaxf(m, fabsf(dq[i]));
        }
        const float s = (m > cfg->step_max) ? cfg->step_max / m : 1.0f;
        for (unsigned i = 0u; i < c->n; i++) {
            q[i] = clip(q[i] + s * dq[i], c->q_min[i], c->q_max[i]);
        }
    }
    if (iters != NULL) {
        *iters = it;
    }
    kin_fk(c, q, &T);
    pose_err(&T, T_goal, e, &e_p, &e_r);
    return e_r < 10.0f * cfg->tol_r && e_p < 10.0f * cfg->tol_p;
}

float kin_servo(const kin_chain_t *c, const float *q, const lie_se3_t *T_d, const float V_d[6],
                const kin_servo_cfg_t *cfg, float *qd, float e_out[6])
{
    lie_se3_t  T, E;
    kin_jac_t  Jb;
    lie_mat6_t Jl;
    float      e[6], Ke[6], Vb[6];

    kin_fk_jacobian_body(c, q, &T, &Jb);
    lie_se3_inv(&T, &E);
    lie_se3_mul(&E, T_d, &E); /* E = T⁻¹·T_d */
    lie_se3_log(&E, e);
    if (e_out != NULL) {
        memcpy(e_out, e, sizeof e);
    }

    /* V_b = Ad_E·V_d + Jl(e)·K·e. Sıra: Ad_E (Ad_E⁻¹ yox), Jl (Jr yox) — bax kin.h. */
    for (int k = 0; k < 3; k++) {
        Ke[k]     = cfg->k_rot * e[k];
        Ke[k + 3] = cfg->k_lin * e[k + 3];
    }
    lie_se3_jl(e, &Jl);
    lie_mat6_mul_vec(&Jl, Ke, Vb);
    if (V_d != NULL) {
        float ff[6];
        lie_se3_Ad_mul(&E, V_d, ff);
        for (int k = 0; k < 6; k++) {
            Vb[k] += ff[k];
        }
    }

    if (!kin_dls(&Jb, c->n, Vb, cfg->lambda, qd)) {
        return 0.0f;
    }
    float r = 1.0f;
    for (unsigned i = 0u; i < c->n; i++) {
        if (c->qd_max[i] > 0.0f) {
            r = fmaxf(r, fabsf(qd[i]) / c->qd_max[i]);
        }
    }
    const float s = 1.0f / r;
    if (r > 1.0f) {
        for (unsigned i = 0u; i < c->n; i++) {
            qd[i] *= s;
        }
    }
    return s;
}
