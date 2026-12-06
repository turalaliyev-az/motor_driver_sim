/*
 * stepper_plant — 2 fazalı hibrid step motor + reduktor + yük modeli (yalnız PC).
 *
 * Sürücü çipi (TMC və s.) ideal cərəyan mənbəyi kimi modelləşdirilib:
 *   ia = I·cos(φ),  ib = I·sin(φ),  φ = mikroaddım · (π/2) / microsteps
 *   T  = Kt·I·sin(φ − Nr·θ)  −  T_detent·sin(4·Nr·θ)
 * Yük altında rotor φ/Nr-dən geri qalır (lag bucağı); moment çatmasa addım itir.
 * Modelləşdirilməyib: yüksək sürətdə əks-EMF səbəbindən moment düşməsi.
 */
#ifndef STEPPER_PLANT_H
#define STEPPER_PLANT_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    double Nr;         /* rotor dişləri (1.8° motor = 50)   */
    double microsteps;
    double Kt;         /* Nm/A                              */
    double I;          /* A, faza cərəyanı                  */
    double T_detent;   /* Nm                                */
    double Jm, b_m;    /* rotor ətaləti, viskoz sönüm       */
    double Tc_m, Ts_m;
    double N;          /* reduktor                          */
    double backlash, k_gear, c_gear;
    double JL, Tc_L, Ts_L, b_L;

    bool    enabled;   /* sürücünün EN pini                 */
    int32_t ustep;     /* sürücüyə verilən mikroaddım       */

    double th_m, w_m, th_L, w_L;
} stepper_plant_t;

void stepper_plant_default(stepper_plant_t *p);
void stepper_plant_step(stepper_plant_t *p, double dt);
/* Yük xaricdədir (Gazebo): plant_step_motor() kimi. Qaytarır: yükə ötürülən moment, Nm. */
double stepper_plant_step_motor(stepper_plant_t *p, double th_L, double w_L, double dt);

#endif
