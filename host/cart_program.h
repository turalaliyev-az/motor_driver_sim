/*
 * cart_program.h — Kartezian demo proqramı: host/master_demo.c (-c) və sim/test_kin.c üçün ortaq.
 *
 * Başlanğıc: ev pozası H (bütün oynaqlar 0: TCP (0.46, 0, 0.57) m, alətin X oxu aşağı).
 * Alət aşağı baxaraq 15 sm enir, üfüqi müstəvidə 12 × 24 sm düzbucaqlı çəkir, öz oxu ətrafında 90°
 * fırlanır (TCP yerində qalır), sonra əyilmə + yer dəyişmə (vint hərəkəti) və evə qayıdış.
 */
#ifndef CART_PROGRAM_H
#define CART_PROGRAM_H

#include "lie.h"

enum {
    CART_WP_LINE  = 0, /* saf translyasiya: TCP düz xətt üzrə, oriyentasiya sabit */
    CART_WP_ROT   = 1, /* saf fırlanma: TCP yerində                               */
    CART_WP_SCREW = 2, /* ümumi: SE(3) geodeziki (vint)                           */
};

typedef struct {
    const char *name;
    int         kind;
    lie_se3_t   T;
} cart_wp_t;

#define CART_PROG_N 9

static inline void cart_wp_at(const lie_se3_t *H, const lie_mat3_t *R, float dx, float dy, float dz, lie_se3_t *T)
{
    T->R    = *R;
    T->p[0] = H->p[0] + dx;
    T->p[1] = H->p[1] + dy;
    T->p[2] = H->p[2] + dz;
}

static inline void cart_rot_body(const lie_mat3_t *R0, const float w[3], lie_mat3_t *R)
{
    lie_mat3_t E;
    lie_so3_exp(w, &E);
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            R->m[i][j] = R0->m[i][0] * E.m[0][j] + R0->m[i][1] * E.m[1][j] + R0->m[i][2] * E.m[2][j];
        }
    }
}

static inline void cart_program(const lie_se3_t *H, cart_wp_t wp[CART_PROG_N])
{
    static const char *names[CART_PROG_N] = {
        "aşağı 15 sm", "+y 12 sm", "-x 12 sm", "-y 24 sm", "+x 12 sm",
        "+y 12 sm", "alət oxu ətrafında 90°", "vint: əyilmə 25° + yer", "evə",
    };
    static const int kinds[CART_PROG_N] = {CART_WP_LINE, CART_WP_LINE, CART_WP_LINE, CART_WP_LINE, CART_WP_LINE,
                                           CART_WP_LINE, CART_WP_ROT,  CART_WP_SCREW, CART_WP_SCREW};
    static const float d[6][3] = {
        {0.0f, 0.0f, -0.15f},  {0.0f, 0.12f, -0.15f},  {-0.12f, 0.12f, -0.15f},
        {-0.12f, -0.12f, -0.15f}, {0.0f, -0.12f, -0.15f}, {0.0f, 0.0f, -0.15f},
    };
    for (int i = 0; i < 6; i++) {
        cart_wp_at(H, &H->R, d[i][0], d[i][1], d[i][2], &wp[i].T);
    }
    /* alətin X oxu (aşağı) ətrafında 90° — fırlanma gövdə çərçivəsində: R = H.R·exp(ω) */
    const float yaw[3]  = {1.57079633f, 0.0f, 0.0f};
    const float tilt[3] = {0.0f, 0.436332313f, 0.0f}; /* alətin Y oxu ətrafında 25° */
    lie_mat3_t  R;
    cart_rot_body(&H->R, yaw, &R);
    cart_wp_at(H, &R, 0.0f, 0.0f, -0.15f, &wp[6].T);
    cart_rot_body(&H->R, tilt, &R);
    cart_wp_at(H, &R, -0.06f, 0.08f, -0.07f, &wp[7].T);
    wp[8].T = *H;
    for (int i = 0; i < CART_PROG_N; i++) {
        wp[i].name = names[i];
        wp[i].kind = kinds[i];
    }
}

#endif /* CART_PROGRAM_H */
