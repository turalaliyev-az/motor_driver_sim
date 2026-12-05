/*
 * Software-in-the-loop simulyasiya:
 *   firmware/motor_ctrl.c (STM32-yə gedəcək eyni kod)  <->  sim/plant.c (motor fizikası)
 *
 * Fizika 100 kHz-də hesablanır, mc_isr() isə real çipdəki kimi 20 kHz-də çağırılır.
 * Nəticələr out/<ssenari>.csv fayllarına yazılır; qrafik üçün: python3 sim/plot.py
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <sys/stat.h>

#include "motor_ctrl.h"
#include "plant.h"

#define PI_D     3.14159265358979323846
#define DEG      (PI_D / 180.0)
#define DT       1e-5 /* fizika addımı, s */
#define CTRL_DIV 5    /* 100 kHz / 5 = 20 kHz kəsilmə */
#define LOG_DIV  20
#define T_END    4.4

#define OUT_NOISE (0.01 * DEG) /* çıxış encoder səs-küyü, rms */
#define I_NOISE   0.01         /* cərəyan ölçmə səs-küyü, A rms */

static const struct { double t, deg; } MOVES[] = {
    {0.2, 90.0}, /* böyük irəli hərəkət        */
    {2.2, 60.0}, /* geri hərəkət: boşluq testi */
    {3.5, 60.3}, /* 0.3°-lik dəqiq addım       */
};
#define N_MOVES (sizeof MOVES / sizeof MOVES[0])

static const struct { double a, b; const char *name; } HOLD[] = {
    {1.9, 2.2, "90° (irəli)"},
    {3.2, 3.5, "60° (geri)"},
    {4.1, 4.4, "60.3° (addım)"},
};
#define N_HOLD (sizeof HOLD / sizeof HOLD[0])

typedef struct {
    const char   *id;
    const char   *name;
    double        backlash_deg;
    mc_feedback_t fb;
} scenario_t;

static const scenario_t SCEN[] = {
    {"A", "backlash yox, yalnız motor encoderi", 0.0, MC_FB_MOTOR},
    {"B", "backlash 1°, yalnız motor encoderi", 1.0, MC_FB_MOTOR},
    {"C", "backlash 1°, yalnız çıxış encoderi", 1.0, MC_FB_OUTPUT},
    {"D", "backlash 1°, ikili döngü (DUAL)", 1.0, MC_FB_DUAL},
};
#define N_SCEN (sizeof SCEN / sizeof SCEN[0])

/* --- təkrarlana bilən səs-küy generatoru (xorshift64 + Box-Muller) --- */
static uint64_t rng_state;

static double urand(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return ((double)(rng_state >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}

static double gauss(double sigma)
{
    return sigma * sqrt(-2.0 * log(urand())) * cos(2.0 * PI_D * urand());
}

/* Absolyut encoder (məs. AS5047P) oxunuşunu simulyasiya et: səs-küy + kvantlama. */
static uint16_t out_encoder_raw(const plant_t *p, int32_t cpr)
{
    const double lsb = 2.0 * PI_D / (double)cpr;
    const long   q   = (long)floor((p->th_L + gauss(OUT_NOISE)) / lsb + 0.5);
    long         r   = q % cpr;
    if (r < 0) {
        r += cpr;
    }
    return (uint16_t)r;
}

/* printf("%-Ns") UTF-8-i bayt kimi sayır; bu funksiya simvol sayına görə doldurur. */
static void print_padded(const char *s, int width, int right)
{
    int chars = 0;
    for (const char *p = s; *p != '\0'; p++) {
        if (((unsigned char)*p & 0xC0u) != 0x80u) {
            chars++;
        }
    }
    if (right) {
        printf("%*s%s", width > chars ? width - chars : 0, "", s);
    } else {
        printf("%s%*s", s, width > chars ? width - chars : 0, "");
    }
}

static void run(const scenario_t *s, double max_err[N_HOLD], uint32_t *fault)
{
    plant_t pl;
    plant_default(&pl);
    pl.backlash = s->backlash_deg * DEG;

    /* Firmware konfiqurasiyası: motor parametrləri plant-dan götürülür.
     * Real cihazda bunlar datasheet-dən və ya avtomatik ölçmədən gələcək. */
    mc_config_t cfg;
    mc_default_config(&cfg);
    cfg.R          = (float)pl.R;
    cfg.L          = (float)pl.L;
    cfg.Kt         = (float)pl.Kt;
    cfg.J_motor    = (float)pl.Jm;
    cfg.J_load     = (float)pl.JL;
    cfg.gear_ratio = (float)pl.N;
    cfg.feedback   = s->fb;

    mc_t mc;
    mc_init(&mc, &cfg);
    mc_output_encoder_update(&mc, out_encoder_raw(&pl, cfg.out_cpr), true);
    mc_enable(&mc, MC_MODE_POSITION);

    char path[64];
    snprintf(path, sizeof path, "out/%s.csv", s->id);
    FILE *f = fopen(path, "w");
    if (f == NULL) {
        perror(path);
        return;
    }
    fprintf(f, "# %s: %s\n", s->id, s->name);
    fprintf(f, "t,setpoint_deg,output_deg,current_A,duty\n");

    for (size_t h = 0; h < N_HOLD; h++) {
        max_err[h] = 0.0;
    }

    double V         = 0.0;
    size_t next_move = 0;
    const long n     = (long)(T_END / DT + 0.5);

    for (long k = 0; k < n; k++) {
        const double t = (double)k * DT;

        if (k % CTRL_DIV == 0) {
            /* --- burada real çipdə ADC kəsilməsi olacaq --- */
            while (next_move < N_MOVES && t >= MOVES[next_move].t) {
                mc_set_position(&mc, (float)(MOVES[next_move].deg * DEG));
                next_move++;
            }
            if (mc_pos_tick_next(&mc)) {
                mc_output_encoder_update(&mc, out_encoder_raw(&pl, cfg.out_cpr), true);
            }
            const uint16_t enc  = (uint16_t)plant_motor_count(&pl, cfg.motor_cpr); /* 16-bit taymer */
            const float    imeas = (float)(pl.i + gauss(I_NOISE));
            const float    duty  = mc_isr(&mc, enc, imeas, (float)pl.Vbus);
            V                    = (double)duty * pl.Vbus; /* orta PWM gərginliyi */
        }

        plant_step(&pl, V, DT);

        if (k % LOG_DIV == 0) {
            const double sp  = (double)mc.sp_pos / DEG;
            const double out = pl.th_L / DEG;
            fprintf(f, "%.5f,%.5f,%.5f,%.4f,%.4f\n", t, sp, out, pl.i, (double)mc.duty);
            for (size_t h = 0; h < N_HOLD; h++) {
                if (t >= HOLD[h].a && t < HOLD[h].b && fabs(sp - out) > max_err[h]) {
                    max_err[h] = fabs(sp - out);
                }
            }
        }
    }
    fclose(f);
    *fault = mc.fault;
}

int main(void)
{
    mkdir("out", 0755);

    printf("Dayanma zamanı çıxış valının maks. xətası (son 0.3 s), dərəcə:\n\n");
    print_padded("Ssenari", 46, 0);
    for (size_t h = 0; h < N_HOLD; h++) {
        print_padded(HOLD[h].name, 16, 1);
    }
    printf("\n");

    for (size_t i = 0; i < N_SCEN; i++) {
        double   err[N_HOLD];
        uint32_t fault = 0;
        rng_state      = 0x9E3779B97F4A7C15ull; /* hər ssenari eyni səs-küylə */
        run(&SCEN[i], err, &fault);

        char label[96];
        snprintf(label, sizeof label, "%s: %s", SCEN[i].id, SCEN[i].name);
        print_padded(label, 46, 0);
        for (size_t h = 0; h < N_HOLD; h++) {
            printf("       %s %6.3f", err[h] <= 0.1 ? "OK" : "XX", err[h]);
        }
        if (fault != 0u) {
            printf("   [FAULT 0x%02x]", (unsigned)fault);
        }
        printf("\n");
    }
    printf("\nOK = |xəta| ≤ 0.1°, XX = hədəf keçilməyib.  CSV: out/*.csv\n");
    return 0;
}
