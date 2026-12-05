/*
 * traj.h — onlayn trapezoid sürət profili (motor_ctrl və stepper_ctrl üçün ortaq).
 * Hədəf hərəkət zamanı dəyişə bilər; profil həmişə vaxtında dayanmağa imkan verən
 * sürətlə (v = sqrt(2·a·d)) hərəkət edir.
 */
#ifndef TRAJ_H
#define TRAJ_H

#include <math.h>
#include <stdbool.h>

/* Bir addım irəlilə. Hədəfə çatıb dayananda true qaytarır. */
static inline bool traj_step(float *pos, float *vel, float target, float vmax, float acc, float dt)
{
    const float d = target - *pos;

    float v_des = sqrtf(2.0f * acc * fabsf(d));
    if (v_des > vmax) {
        v_des = vmax;
    }
    v_des = copysignf(v_des, d);

    float       dv     = v_des - *vel;
    const float dv_max = acc * dt;
    if (dv > dv_max) {
        dv = dv_max;
    } else if (dv < -dv_max) {
        dv = -dv_max;
    }
    const float v_new = *vel + dv;
    const float step  = 0.5f * (*vel + v_new) * dt;

    if (d * step > 0.0f && fabsf(step) >= fabsf(d)) {
        *pos = target;
        *vel = 0.0f;
        return true;
    }
    *pos += step;
    *vel = v_new;
    return (*pos == target) && (*vel == 0.0f);
}

/* Cari sürətlə `acc` təcili ilə dayanmaq üçün lazım olan son nöqtə. */
static inline float traj_stop_point(float pos, float vel, float acc)
{
    return pos + vel * fabsf(vel) / (2.0f * acc);
}

#endif /* TRAJ_H */
