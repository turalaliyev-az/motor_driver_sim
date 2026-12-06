/*
 * cart.c — bax: cart.h
 */
#include "cart.h"

#include <math.h>
#include <string.h>

/* min-jerk: s(x) = x³(10 − 15x + 6x²),  s'(x) = 30x²(1 − x)² */
static float mj_s(float x)
{
    x = (x < 0.0f) ? 0.0f : ((x > 1.0f) ? 1.0f : x);
    return x * x * x * (10.0f + x * (-15.0f + 6.0f * x));
}

static float mj_ds(float x)
{
    if (x <= 0.0f || x >= 1.0f) {
        return 0.0f;
    }
    const float y = x * (1.0f - x);
    return 30.0f * y * y;
}

static float norm3(const float v[3])
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

/* T0·exp(s·ξ) */
static void geodesic(const cart_t *c, float s, lie_se3_t *T)
{
    float     x[6];
    lie_se3_t E;
    for (int k = 0; k < 6; k++) {
        x[k] = s * c->xi[k];
    }
    lie_se3_exp(x, &E);
    lie_se3_mul(&c->T0, &E, T);
}

static void fault(cart_t *c, uint32_t f)
{
    c->flags |= f;
    c->state = CART_FAULT;
    for (unsigned i = 0u; i < c->chain->n; i++) {
        c->qd[i] = 0.0f;
    }
}

void cart_default_config(cart_cfg_t *cfg)
{
    cfg->dt           = 0.002f;
    cfg->v_max        = 0.15f;
    cfg->w_max        = 1.0f;
    cfg->a_max        = 0.8f;
    cfg->alpha_max    = 4.0f;
    cfg->t_min        = 0.2f;
    cfg->t_stop       = 0.25f;
    cfg->err_p_max    = 0.005f;
    cfg->err_r_max    = 0.05f;
    cfg->servo.k_rot  = 20.0f; /* k·dt = 0.04: diskret döngü üçün kifayət qədər kiçik */
    cfg->servo.k_lin  = 20.0f;
    cfg->servo.lambda = 5e-3f;
}

void cart_init(cart_t *c, const kin_chain_t *chain, const cart_cfg_t *cfg, const float *q)
{
    memset(c, 0, sizeof *c);
    c->chain = chain;
    c->cfg   = *cfg;
    cart_reset(c, q);
}

void cart_reset(cart_t *c, const float *q)
{
    for (unsigned i = 0u; i < c->chain->n; i++) {
        c->q[i]  = q[i];
        c->qd[i] = 0.0f;
    }
    kin_fk(c->chain, c->q, &c->Td);
    c->T0 = c->Td;
    memset(c->xi, 0, sizeof c->xi);
    memset(c->e, 0, sizeof c->e);
    c->state    = CART_IDLE;
    c->flags    = 0u;
    c->rate     = 1.0f;
    c->s        = 0.0f;
    c->sd       = 0.0f;
    c->e_p_peak = 0.0f;
    c->e_r_peak = 0.0f;
}

static bool start_segment(cart_t *c, const lie_se3_t *T_goal)
{
    /* Hədəf çatılandırmı? IK cari mövqedən (limitlər daxilində). */
    float        qi[KIN_MAX_J];
    kin_ik_cfg_t ik;
    kin_ik_default(&ik);
    memcpy(qi, c->q, sizeof qi);
    if (!kin_ik(c->chain, T_goal, qi, &ik, NULL)) {
        c->flags |= CART_F_UNREACHABLE;
        return false;
    }

    lie_se3_t D;
    c->T0 = c->Td; /* istinad kəsilməsin: əvvəlki seqmentin sonundan */
    lie_se3_inv(&c->T0, &D);
    lie_se3_mul(&D, T_goal, &D);
    lie_se3_log(&D, c->xi);

    const cart_cfg_t *g  = &c->cfg;
    const float       lw = norm3(c->xi), lv = norm3(&c->xi[3]);
    float             T  = g->t_min;
    T                    = fmaxf(T, 1.875f * lv / g->v_max);
    T                    = fmaxf(T, 1.875f * lw / g->w_max);
    T                    = fmaxf(T, sqrtf(5.7735f * lv / g->a_max));
    T                    = fmaxf(T, sqrtf(5.7735f * lw / g->alpha_max));

    c->dur      = T;
    c->tau      = 0.0f;
    c->rate     = 1.0f;
    c->s        = 0.0f;
    c->sd       = 0.0f;
    c->e_p_peak = 0.0f;
    c->e_r_peak = 0.0f;
    c->flags &= ~(CART_F_UNREACHABLE | CART_F_VEL_LIMIT);
    c->state = CART_MOVING;
    return true;
}

bool cart_move_to(cart_t *c, const lie_se3_t *T_goal)
{
    if (c->state != CART_IDLE) {
        return false;
    }
    return start_segment(c, T_goal);
}

bool cart_move_rel(cart_t *c, const float xi_tool[6])
{
    if (c->state != CART_IDLE) {
        return false;
    }
    lie_se3_t E, G;
    lie_se3_exp(xi_tool, &E);
    lie_se3_mul(&c->Td, &E, &G);
    return start_segment(c, &G);
}

void cart_stop(cart_t *c)
{
    if (c->state != CART_MOVING) {
        return;
    }
    c->s0  = c->s;
    c->sd0 = c->sd;
    if (!(c->sd0 > 1e-6f)) {
        c->state = CART_IDLE; /* T_d olduğu yerdə qalır */
        return;
    }
    /* sabit yavaşıma; s 1-i keçməsin */
    c->t_s   = fminf(c->cfg.t_stop, 2.0f * (1.0f - c->s0) / c->sd0);
    c->t_in  = 0.0f;
    c->state = CART_STOPPING;
}

void cart_step(cart_t *c)
{
    const kin_chain_t *ch = c->chain;
    float              Vd[6];
    bool               ff = false;

    if (c->state == CART_FAULT) {
        return;
    }
    if (c->state == CART_MOVING) {
        const float x = c->tau / c->dur;
        c->s          = mj_s(x);
        c->sd         = mj_ds(x) / c->dur * c->rate;
        ff            = true;
    } else if (c->state == CART_STOPPING) {
        const float t = c->t_in;
        c->s          = c->s0 + c->sd0 * (t - t * t / (2.0f * c->t_s));
        c->sd         = c->sd0 * (1.0f - t / c->t_s);
        ff            = true;
    }
    if (ff) {
        geodesic(c, c->s, &c->Td);
        for (int k = 0; k < 6; k++) {
            Vd[k] = c->sd * c->xi[k];
        }
    }

    const float scale = kin_servo(ch, c->q, &c->Td, ff ? Vd : NULL, &c->cfg.servo, c->qd, c->e);
    const float e_r   = norm3(c->e), e_p = norm3(&c->e[3]);
    c->e_p_peak       = fmaxf(c->e_p_peak, e_p);
    c->e_r_peak       = fmaxf(c->e_r_peak, e_r);
    if (!(scale > 0.0f) || e_p > c->cfg.err_p_max || e_r > c->cfg.err_r_max) {
        fault(c, CART_F_TRACKING);
        return;
    }
    if (scale < 1.0f) {
        c->flags |= CART_F_VEL_LIMIT;
    }

    bool limit = false;
    for (unsigned i = 0u; i < ch->n; i++) {
        float qn = c->q[i] + c->qd[i] * c->cfg.dt;
        if (qn < ch->q_min[i]) {
            qn    = ch->q_min[i];
            limit = true;
        } else if (qn > ch->q_max[i]) {
            qn    = ch->q_max[i];
            limit = true;
        }
        c->q[i] = qn;
    }
    if (limit) {
        fault(c, CART_F_JOINT_LIMIT);
        return;
    }

    if (c->state == CART_MOVING) {
        c->rate = scale; /* oynaq sürəti limitində istinad vaxtı yavaşıyır, yol eyni qalır */
        c->tau += c->rate * c->cfg.dt;
        if (c->tau >= c->dur) {
            c->tau = c->dur;
            c->s   = 1.0f;
            c->sd  = 0.0f;
            geodesic(c, 1.0f, &c->Td);
            c->state = CART_IDLE;
        }
    } else if (c->state == CART_STOPPING) {
        c->t_in += c->cfg.dt;
        if (c->t_in >= c->t_s) {
            c->s  = c->s0 + 0.5f * c->sd0 * c->t_s;
            c->sd = 0.0f;
            geodesic(c, c->s, &c->Td);
            c->state = CART_IDLE;
        }
    }
}
