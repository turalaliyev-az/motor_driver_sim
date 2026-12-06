#include "stepper_plant.h"
#include "plant.h"

#include <math.h>
#include <string.h>

#define PI_D 3.14159265358979323846

void stepper_plant_default(stepper_plant_t *p)
{
    memset(p, 0, sizeof *p);
    /* NEMA17, 1.8°, 0.4 Nm saxlama momenti + 5:1 planetar reduktor */
    p->Nr         = 50.0;
    p->microsteps = 16.0;
    p->Kt         = 0.27;
    p->I          = 1.5;
    p->T_detent   = 0.015;
    p->Jm         = 5.4e-6;
    p->b_m        = 1.0e-3;
    p->Tc_m       = 0.002;
    p->Ts_m       = 0.003;
    p->N          = 5.0;
    p->backlash   = 0.5 * PI_D / 180.0; /* ucuz planetar reduktor */
    p->k_gear     = 500.0;
    p->c_gear     = 0.5;
    p->JL         = 0.005;
    p->Tc_L       = 0.10;
    p->Ts_L       = 0.15;
    p->b_L        = 0.005;
}

void stepper_plant_step(stepper_plant_t *p, double dt)
{
    const double th_e = p->Nr * p->th_m;
    double       Tmot = -p->T_detent * sin(4.0 * th_e);
    if (p->enabled) {
        const double phi = (double)p->ustep * (PI_D / 2.0) / p->microsteps;
        Tmot += p->Kt * p->I * sin(phi - th_e);
    }

    const double Tg = plant_gear_torque(p->th_m / p->N - p->th_L, p->w_m / p->N - p->w_L,
                                        p->backlash / 2.0, p->k_gear, p->c_gear);

    const double Tm = Tmot - Tg / p->N - p->b_m * p->w_m;
    const double TL = Tg - p->b_L * p->w_L;

    p->w_m = plant_friction_step(p->w_m, Tm, p->Tc_m, p->Ts_m, p->Jm, 1e-4, dt);
    p->w_L = plant_friction_step(p->w_L, TL, p->Tc_L, p->Ts_L, p->JL, 1e-5, dt);

    p->th_m += p->w_m * dt;
    p->th_L += p->w_L * dt;
}

double stepper_plant_step_motor(stepper_plant_t *p, double th_L, double w_L, double dt)
{
    p->th_L           = th_L;
    p->w_L            = w_L;
    const double th_e = p->Nr * p->th_m;
    double       Tmot = -p->T_detent * sin(4.0 * th_e);
    if (p->enabled) {
        const double phi = (double)p->ustep * (PI_D / 2.0) / p->microsteps;
        Tmot += p->Kt * p->I * sin(phi - th_e);
    }
    const double Tg = plant_gear_torque(p->th_m / p->N - th_L, p->w_m / p->N - w_L, p->backlash / 2.0,
                                        p->k_gear, p->c_gear);
    const double Tm = Tmot - Tg / p->N - p->b_m * p->w_m;
    p->w_m          = plant_friction_step(p->w_m, Tm, p->Tc_m, p->Ts_m, p->Jm, 1e-4, dt);
    p->th_m += p->w_m * dt;
    return Tg;
}
