#include "plant.h"

#include <math.h>
#include <string.h>

#define PI_D 3.14159265358979323846

void plant_default(plant_t *p)
{
    memset(p, 0, sizeof *p);
    p->Vbus     = 24.0;
    p->R        = 2.0;
    p->L        = 1.0e-3;
    p->Kt       = 0.05;
    p->Jm       = 1.0e-5;
    p->Tc_m     = 0.005;
    p->Ts_m     = 0.006;
    p->b_m      = 1e-6;
    p->N        = 100.0;
    p->backlash = 1.0 * PI_D / 180.0;
    p->k_gear   = 2000.0;
    p->c_gear   = 2.0;
    p->JL       = 0.01;
    p->Tc_L     = 0.3;
    p->Ts_L     = 0.4;
    p->b_L      = 0.01;
    p->T_grav   = 0.0; /* 0 = üfüqi oynaq: boşluq üçün ən pis hal */
}

/* Karnopp sürtünmə modeli: ilişmə (stick) + sürüşmə (slip). */
double plant_friction_step(double w, double T, double Tc, double Ts, double J,
                           double w_eps, double dt)
{
    double a;
    if (fabs(w) < w_eps) {
        if (fabs(T) <= Ts) {
            return 0.0; /* ilişib qalır */
        }
        a = (T - copysign(Tc, T)) / J;
    } else {
        a = (T - copysign(Tc, w)) / J;
    }
    double w_new = w + a * dt;
    if (w != 0.0 && w * w_new < 0.0) {
        w_new = 0.0; /* sürtünmə hərəkətin işarəsini dəyişə bilməz */
    }
    return w_new;
}

/* Reduktor: boşluq daxilində moment ötürülmür, kontaktda yay + sönüm.
 * d, dd: (motor/N - yük) bucaq və sürət fərqi. Nəticə: yükə ötürülən moment. */
double plant_gear_torque(double d, double dd, double half, double k, double c)
{
    if (d > half) {
        return fmax(0.0, k * (d - half) + c * dd);
    }
    if (d < -half) {
        return fmin(0.0, k * (d + half) + c * dd);
    }
    return 0.0;
}

void plant_step(plant_t *p, double V, double dt)
{
    const double half = p->backlash / 2.0;
    const double di   = (V - p->R * p->i - p->Kt * p->w_m) / p->L;

    const double Tg = plant_gear_torque(p->th_m / p->N - p->th_L, p->w_m / p->N - p->w_L, half,
                                        p->k_gear, p->c_gear);

    const double Tm = p->Kt * p->i - Tg / p->N - p->b_m * p->w_m;
    const double TL = Tg - p->T_grav * cos(p->th_L) - p->b_L * p->w_L;

    p->w_m = plant_friction_step(p->w_m, Tm, p->Tc_m, p->Ts_m, p->Jm, 1e-4, dt);
    p->w_L = plant_friction_step(p->w_L, TL, p->Tc_L, p->Ts_L, p->JL, 1e-5, dt);

    p->i += di * dt;
    p->th_m += p->w_m * dt;
    p->th_L += p->w_L * dt;
}

double plant_step_motor(plant_t *p, double V, double th_L, double w_L, double dt)
{
    p->th_L           = th_L;
    p->w_L            = w_L;
    const double di   = (V - p->R * p->i - p->Kt * p->w_m) / p->L;
    const double Tg   = plant_gear_torque(p->th_m / p->N - th_L, p->w_m / p->N - w_L, p->backlash / 2.0,
                                          p->k_gear, p->c_gear);
    const double Tm   = p->Kt * p->i - Tg / p->N - p->b_m * p->w_m;
    p->w_m            = plant_friction_step(p->w_m, Tm, p->Tc_m, p->Ts_m, p->Jm, 1e-4, dt);
    p->i += di * dt;
    p->th_m += p->w_m * dt;
    return Tg;
}

int32_t plant_motor_count(const plant_t *p, int32_t cpr)
{
    return (int32_t)floor(p->th_m / (2.0 * PI_D / (double)cpr));
}
