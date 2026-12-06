/*
 * bench_kin — firmware/kin funksiyalarının hesablama həcmi: bir çağırışa düşən instruksiya sayı.
 *
 *   make bench    (valgrind --tool=callgrind lazımdır)
 *
 * Real MCU olmadan icra müddətini təxmin etmək üçündür. Ölçülən x86-64 instruksiyalarıdır (skalyar,
 * -O2 -fno-tree-vectorize). Cortex-M4F və ESP32-S3-də float əməliyyatlarının çoxu 1 dövrdür, bölmə
 * və kvadrat kök ~14 dövr, yaddaş əməliyyatları 1–2 dövr. Ona görə təxmini 1–2 dövr/instruksiya
 * götürülür. Dəqiq rəqəm üçün MCU-da DWT->CYCCNT (STM32) və ya esp_cpu_get_cycle_count() (ESP32) ilə ölçün.
 */
#include <stdio.h>
#include <string.h>

#include "arm_model.h"
#include "cart.h"
#include "cart_program.h"
#include "kin.h"
#include "lie.h"

#define N 1000

static volatile float sink;
static const float    Q[ARM_N_JOINTS] = {0.3f, -0.5f, 0.6f, 0.4f, 0.7f, 0.2f};
static const float    XI[6]           = {0.3f, -0.2f, 0.5f, 0.1f, 0.05f, -0.2f};

#define NOINLINE __attribute__((noinline))

NOINLINE static void bench_se3_exp(void)
{
    lie_se3_t T;
    for (int i = 0; i < N; i++) {
        lie_se3_exp(XI, &T);
        sink = T.p[0];
    }
}

NOINLINE static void bench_se3_log(void)
{
    lie_se3_t T;
    float     xi[6];
    lie_se3_exp(XI, &T);
    for (int i = 0; i < N; i++) {
        lie_se3_log(&T, xi);
        sink = xi[0];
    }
}

NOINLINE static void bench_se3_jl(void)
{
    lie_mat6_t J;
    for (int i = 0; i < N; i++) {
        lie_se3_jl(XI, &J);
        sink = J.m[3][0];
    }
}

NOINLINE static void bench_fk(void)
{
    lie_se3_t T;
    for (int i = 0; i < N; i++) {
        kin_fk(&kin_arm_model, Q, &T);
        sink = T.p[0];
    }
}

NOINLINE static void bench_fk_jacobian_body(void)
{
    lie_se3_t T;
    kin_jac_t J;
    for (int i = 0; i < N; i++) {
        kin_fk_jacobian_body(&kin_arm_model, Q, &T, &J);
        sink = J.m[0][0];
    }
}

NOINLINE static void bench_dls(void)
{
    lie_se3_t T;
    kin_jac_t J;
    float     dq[KIN_MAX_J];
    kin_fk_jacobian_body(&kin_arm_model, Q, &T, &J);
    for (int i = 0; i < N; i++) {
        kin_dls(&J, ARM_N_JOINTS, XI, 5e-3f, dq);
        sink = dq[0];
    }
}

NOINLINE static void bench_servo(void)
{
    lie_se3_t T, E, Td;
    float     qd[KIN_MAX_J];
    const kin_servo_cfg_t cfg = {20.0f, 20.0f, 5e-3f};
    kin_fk(&kin_arm_model, Q, &T);
    lie_se3_exp((const float[6]){0.01f, 0.0f, 0.0f, 0.001f, 0.0f, 0.0f}, &E);
    lie_se3_mul(&T, &E, &Td);
    for (int i = 0; i < N; i++) {
        sink = kin_servo(&kin_arm_model, Q, &Td, XI, &cfg, qd, NULL);
    }
}

NOINLINE static void bench_cart_step(void)
{
    cart_cfg_t cfg;
    cart_t     C;
    cart_default_config(&cfg);
    const float q0[ARM_N_JOINTS] = {0};
    cart_init(&C, &kin_arm_model, &cfg, q0);
    cart_wp_t wp[CART_PROG_N];
    const lie_se3_t H = C.Td;
    cart_program(&H, wp);
    (void)cart_move_to(&C, &wp[3].T); /* 3 s-lik seqment: N addım hamısı hərəkətdədir */
    for (int i = 0; i < N; i++) {
        cart_step(&C);
        sink = C.q[0];
    }
}

NOINLINE static void bench_ik(void)
{
    /* cart_move_to-nun çatılandırma yoxlaması: bir dəfə, hərəkətin əvvəlində */
    lie_se3_t    Tg;
    kin_ik_cfg_t cfg;
    kin_ik_default(&cfg);
    kin_fk(&kin_arm_model, Q, &Tg);
    for (int i = 0; i < N / 10; i++) {
        float q[ARM_N_JOINTS];
        for (int k = 0; k < ARM_N_JOINTS; k++) {
            q[k] = Q[k] + ((k & 1) ? 0.2f : -0.2f);
        }
        sink = (float)kin_ik(&kin_arm_model, &Tg, q, &cfg, NULL);
    }
}

int main(void)
{
    bench_se3_exp();
    bench_se3_log();
    bench_se3_jl();
    bench_fk();
    bench_fk_jacobian_body();
    bench_dls();
    bench_servo();
    bench_cart_step();
    bench_ik();
    printf("bench_kin: hazır (instruksiya sayları üçün: make bench)\n");
    return 0;
}
