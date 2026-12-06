/* AVTOMATİK YARADILIB: tools/gen_kin_ref.py — əl ilə dəyişməyin. */
#include "arm_model.h"

/* S: fəza vint oxları (ω, v), q = 0-da. M: alətin q = 0 pozası. */
const kin_chain_t kin_arm_model = {
    .n = ARM_N_JOINTS,
    .S = {
        {0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f},
        {0.0f, -1.0f, 0.0f, 0.34f, 0.0f, 0.0f},
        {0.0f, -1.0f, 0.0f, 0.76f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f, -0.76f, 0.0f, 0.36f},
        {1.0f, 0.0f, 0.0f, 0.0f, 0.76f, 0.0f},
        {0.0f, 0.0f, -1.0f, 0.0f, 0.46f, 0.0f},
    },
    .M = {.R = {.m = {{0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f}, {-1.0f, 0.0f, 0.0f}}}, .p = {0.46f, 0.0f, 0.57f}},
    .q_min  = {-2.96705973f, -2.0943951f, -0.785398163f, -2.0943951f, -4.71238898f, -12.5663706f},
    .q_max  = {2.96705973f, 2.0943951f, 2.7925268f, 2.0943951f, 4.71238898f, 12.5663706f},
    .qd_max = {3.0f, 3.0f, 3.0f, 3.0f, 8.0f, 12.0f},
};
