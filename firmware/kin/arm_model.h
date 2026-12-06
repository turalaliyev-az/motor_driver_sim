/* AVTOMATİK YARADILIB: tools/gen_kin_ref.py — əl ilə dəyişməyin. */
/* Robot qolu: base_link -> tool0 (joint_1, joint_2, joint_3, joint_4, joint_5, joint_6). Mənbə: robot_arm_description URDF. */
#ifndef ARM_MODEL_H
#define ARM_MODEL_H

#include "kin.h"

#define ARM_N_JOINTS 6u

extern const kin_chain_t kin_arm_model;

#endif /* ARM_MODEL_H */
