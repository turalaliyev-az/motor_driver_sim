/*
 * plant — motor + reduktor (boşluq və sərtliklə) + yük modeli.
 * Yalnız PC simulyasiyası üçündür; firmware-ə daxil edilmir.
 * Burada double istifadə olunur, çünki bu, "real dünya" modelidir.
 */
#ifndef PLANT_H
#define PLANT_H

#include <stdint.h>

typedef struct {
    /* parametrlər */
    double Vbus;     /* V                                      */
    double R, L, Kt; /* Ω, H, Nm/A                             */
    double Jm;       /* kg·m², rotor                           */
    double Tc_m;     /* Nm, motor Coulomb sürtünməsi            */
    double Ts_m;     /* Nm, motor statik sürtünməsi             */
    double b_m;      /* Nm·s/rad                               */
    double N;        /* reduksiya nisbəti                       */
    double backlash; /* rad, çıxış tərəfdə tam boşluq           */
    double k_gear;   /* Nm/rad                                  */
    double c_gear;   /* Nm·s/rad                                */
    double JL;       /* kg·m², yük                              */
    double Tc_L;     /* Nm, yük Coulomb sürtünməsi              */
    double Ts_L;     /* Nm, yük statik sürtünməsi               */
    double b_L;      /* Nm·s/rad                                */
    double T_grav;   /* Nm, qravitasiya (maks., cos(θ) ilə)     */

    /* vəziyyət */
    double i;          /* A                                     */
    double th_m, w_m;  /* rad, rad/s — motor valı               */
    double th_L, w_L;  /* rad, rad/s — çıxış valı               */
} plant_t;

void    plant_default(plant_t *p);
void    plant_step(plant_t *p, double V, double dt);
/* Yük xaricdədir (məs. Gazebo): th_L, w_L verilir, yalnız motor və reduktor inteqrallanır.
 * Qaytarır: reduktorun yükə ötürdüyü moment, Nm (T_grav, JL və yük sürtünməsi istifadə olunmur). */
double  plant_step_motor(plant_t *p, double V, double th_L, double w_L, double dt);
int32_t plant_motor_count(const plant_t *p, int32_t cpr);

/* Ortaq mexanika köməkçiləri (step motor modeli də istifadə edir) */
double plant_friction_step(double w, double T, double Tc, double Ts, double J, double w_eps, double dt);
double plant_gear_torque(double d, double dd, double half, double k, double c);

#endif
