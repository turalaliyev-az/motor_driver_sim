/*
 * test_ident — DC oynağının identifikasiyası (firmware/mc_ident.c) fizika modelində (sim/plant.c):
 * motor, elastik reduktor + boşluq, Karnopp sürtünməsi (motor və yük tərəfində), qravitasiya,
 * cərəyan sensorunun səs-küyü və ofseti, 2000 cpr motor encoderi, 14 bitlik çıxış encoderi (səs-küylü).
 *
 * Hər halda modelin "həqiqi" parametrləri ilə identifikasiyanın nəticəsi müqayisə olunur.
 * Gözlənilən dəyərlər motor valına gətirilir:  J = Jm + JL/N²,  Tc = Tc_m + Tc_L/N,  b = b_m + b_L/N²,
 * Tg = T_grav/N,  boşluq = b + 2·Tc_L/k (reduktorun sürtünmədən burulması).
 * Qravitasiya sürtünmədən böyükdürsə (T_grav > Tc_L) dişlər hər iki istiqamətdə bir tərəfdə qalır: boşluq
 * görünmür, yalnız 2·Tc_L/k burulma qalır — bu, həmin pozada fiziki olaraq düzgün nəticədir.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "motor_ctrl.h"
#include "plant.h"

#define PI_D 3.14159265358979323846
#define DEG  (PI_D / 180.0)
#define DT   1e-5

static int n_ok, n_fail;

static void check(int ok, const char *fmt, double got, double want, double tol_rel)
{
    char what[160];
    snprintf(what, sizeof what, fmt, got, want);
    if (ok) {
        n_ok++;
        printf("    ok    %-60s (±%.0f%%)\n", what, tol_rel * 100.0);
    } else {
        n_fail++;
        printf("    XƏTA  %-60s (±%.0f%%)\n", what, tol_rel * 100.0);
    }
}

static void near(const char *name, const char *unit, double got, double want, double tol_rel)
{
    char fmt[128];
    snprintf(fmt, sizeof fmt, "%s = %%.4g %s (model %%.4g)", name, unit);
    check(fabs(got - want) <= tol_rel * fabs(want), fmt, got, want, tol_rel);
}

static void is_true(int ok, const char *what)
{
    if (ok) {
        n_ok++;
        printf("    ok    %s\n", what);
    } else {
        n_fail++;
        printf("    XƏTA  %s\n", what);
    }
}

/* --- səs-küy --- */
static uint64_t rng = 0x243F6A8885A308D3ull;
static double   urand(void)
{
    rng ^= rng << 13;
    rng ^= rng >> 7;
    rng ^= rng << 17;
    return ((double)(rng >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}
static double gauss(double s)
{
    return s * sqrt(-2.0 * log(urand())) * cos(2.0 * PI_D * urand());
}

typedef struct {
    plant_t     pl;
    mc_config_t cfg;
    double      i_pol;    /* cərəyan sensorunun polaritəsi (+1 / −1) */
    double      i_off;    /* A: ölçmənin ofseti (kalibrləmədən sonra qalan) */
    double      i_noise;  /* A */
    double      vd;       /* V: körpünün ölü vaxtı (sgn(i) ilə) */
    double      abort_at; /* s: bu anda mc_disable() (0 = yox) */
    bool        out_ok;   /* çıxış encoderi qoşulub */
    unsigned    isr_div;  /* ISR periodu = isr_div × 10 µs */
} case_t;

typedef struct {
    mc_t   mc;
    double t;
} run_t;

static void run(const case_t *c, run_t *r, mci_config_t icfg)
{
    plant_t p = c->pl;
    memset(r, 0, sizeof *r);
    mc_init(&r->mc, &c->cfg);
    mc_t *m = &r->mc;
    double V = 0.0;
    /* bir az gözlə: encoderlər başlasın */
    unsigned long k = 0;
    bool          started = false;
    while (r->t < 6.0) {
        if (k % c->isr_div == 0u) {
            if (mc_pos_tick_next(m) && c->out_ok) {
                const double lsb = 2.0 * PI_D / 16384.0;
                long         raw = (long)floor((p.th_L + gauss(0.01 * DEG)) / lsb + 0.5) % 16384;
                mc_output_encoder_update(m, (uint16_t)(raw < 0 ? raw + 16384 : raw), true);
            }
            const uint16_t enc  = (uint16_t)plant_motor_count(&p, c->cfg.motor_cpr);
            const double   im   = c->i_pol * p.i + c->i_off + gauss(c->i_noise);
            const float    duty = mc_isr(m, enc, (float)im, (float)p.Vbus);
            V                   = (double)duty * p.Vbus;
            if (m->mode != MC_MODE_DISABLED && fabs(p.i) > 1e-3) {
                V -= c->vd * (p.i > 0.0 ? 1.0 : -1.0);
            }
            if (!started && r->t > 0.02) {
                (void)mc_ident_start(m, &icfg);
                started = true;
            }
            if (c->abort_at > 0.0 && r->t > c->abort_at && m->id.state == MCI_RUNNING) {
                mc_disable(m);
            }
            if (started && m->id.state != MCI_RUNNING) {
                break;
            }
        }
        plant_step(&p, V, DT);
        r->t += DT;
        k++;
    }
}

static void base_case(case_t *c)
{
    memset(c, 0, sizeof *c);
    plant_default(&c->pl);
    mc_default_config(&c->cfg);
    c->cfg.f_isr_hz = 20000.0f;
    c->isr_div      = 5u;
    c->cfg.i_max    = 3.0f;
    c->cfg.i_trip   = 6.0f;
    c->i_pol        = 1.0;
    c->i_noise      = 0.01;
    c->out_ok       = true;
}

static void print_res(const mc_t *m, double t)
{
    const mci_result_t *r = &m->id.res;
    printf("    nəticə (%.2f s): R %.3f Ω, L %.3f mH, Kt %.4f Nm/A, Vd %.3f V, J %.3e kg·m², Tc %.4f Nm, b %.2e, "
           "Tg %.4f Nm,\n             N %.2f, boşluq %.3f°, dir %d/%d, i_off %.3f A, qalıq %.3f V, sabit %u\n",
           t, (double)r->R, (double)r->L * 1e3, (double)r->Kt, (double)r->Vd, (double)r->J, (double)r->Tc,
           (double)r->b, (double)r->Tg, (double)r->gear, (double)r->backlash / DEG, r->motor_dir, r->out_dir,
           (double)r->i_offset, (double)r->fit_rms, r->n_steady);
}

static void expect_model(const case_t *c, const mc_t *m, double tol_j)
{
    const plant_t      *p = &c->pl;
    const mci_result_t *r = &m->id.res;
    const double        N = p->N;
    near("R", "Ω", r->R, p->R, 0.05);
    near("L", "H", r->L, p->L, 0.05);
    near("Kt", "Nm/A", r->Kt, p->Kt, 0.03);
    near("J", "kg·m²", r->J, p->Jm + p->JL / (N * N), tol_j);
    near("Tc", "Nm", r->Tc, p->Tc_m + p->Tc_L / N, 0.10);
    if (c->out_ok) {
        near("N", "", r->gear, N, 0.01);
        near("boşluq", "°", r->backlash / DEG, (p->backlash + 2.0 * p->Tc_L / p->k_gear) / DEG, 0.05);
    }
}

int main(void)
{
    printf("test_ident: DC oynağının parametrlərinin identifikasiyası (firmware/mc_ident.c), fizika modeli ilə\n");
    const mci_config_t icfg = {0.0f, (float)(15.0 * DEG)};
    static run_t       r;
    case_t             c;

    printf("\n[1] J1 kimi: 100:1, yük 0.01 kg·m², boşluq 1°, qravitasiya yoxdur\n");
    base_case(&c);
    run(&c, &r, icfg);
    print_res(&r.mc, r.t);
    is_true(r.mc.id.state == MCI_DONE && r.mc.mode == MC_MODE_DISABLED, "bitdi, oynaq söndürülüb");
    expect_model(&c, &r.mc, 0.05);
    is_true(r.mc.id.res.motor_dir == 1 && r.mc.id.res.out_dir == 1, "istiqamətlər +1/+1");
    is_true(fabs(r.mc.id.res.Tg) < 0.002, "sabit yük ≈ 0");

    printf("\n[2] konfiqurasiya səhvdir: MOTOR_DIR = -1, OUT_DIR = -1, reduksiya 50 — identifikasiya düzgününü verir\n");
    base_case(&c);
    c.cfg.motor_dir  = -1;
    c.cfg.out_dir    = -1;
    c.cfg.gear_ratio = 50.0f;
    run(&c, &r, icfg);
    print_res(&r.mc, r.t);
    is_true(r.mc.id.state == MCI_DONE, "bitdi");
    is_true(r.mc.id.res.motor_dir == 1 && r.mc.id.res.out_dir == 1, "düzgün istiqamətlər: +1/+1");
    near("N", "", r.mc.id.res.gear, 100.0, 0.01);

    printf("\n[3] çiyin kimi ağır yük: 1.0 kg·m² (τm ≈ 90 ms, elastik reduktorda 7 Hz) — təcil düzəlişi\n");
    base_case(&c);
    c.pl.JL      = 1.0;
    c.cfg.J_load = 1.0f;
    run(&c, &r, icfg);
    print_res(&r.mc, r.t);
    is_true(r.mc.id.state == MCI_DONE, "bitdi");
    expect_model(&c, &r.mc, 0.05);

    printf("\n[3b] qravitasiya 0.6 Nm (sürtünmə saxlayır): sabit yük Tg; dişlər bir tərəfdə qalır → boşluq görünmür\n");
    base_case(&c);
    c.pl.T_grav = 0.6;
    run(&c, &r, icfg);
    print_res(&r.mc, r.t);
    is_true(r.mc.id.state == MCI_DONE, "bitdi");
    near("R", "Ω", r.mc.id.res.R, c.pl.R, 0.05);
    near("Kt", "Nm/A", r.mc.id.res.Kt, c.pl.Kt, 0.03);
    near("J", "kg·m²", r.mc.id.res.J, c.pl.Jm + c.pl.JL / (c.pl.N * c.pl.N), 0.05);
    near("Tc", "Nm", r.mc.id.res.Tc, c.pl.Tc_m + c.pl.Tc_L / c.pl.N, 0.10);
    near("Tg", "Nm", r.mc.id.res.Tg, c.pl.T_grav / c.pl.N, 0.10);
    near("N", "", r.mc.id.res.gear, c.pl.N, 0.01);
    is_true(r.mc.id.res.backlash < 0.1 * DEG, "boşluq < 0.1° (yalnız elastik burulma 2·Tc_L/k ≈ 0.017°)");

    printf("\n[4] real körpü: ölü vaxt + fırça 0.5 V, cərəyan ofseti 30 mA, səs-küy 30 mA\n");
    base_case(&c);
    c.vd      = 0.5;
    c.i_off   = 0.03;
    c.i_noise = 0.03;
    run(&c, &r, icfg);
    print_res(&r.mc, r.t);
    is_true(r.mc.id.state == MCI_DONE, "bitdi");
    expect_model(&c, &r.mc, 0.05);
    near("Vd", "V", r.mc.id.res.Vd, 0.5, 0.15);
    near("i_off", "A", r.mc.id.res.i_offset, 0.03, 0.2);

    printf("\n[5] başqa motor: R 0.6 Ω, L 0.25 mH, Kt 0.12 Nm/A, 50:1, çıxış encoderi yoxdur\n");
    base_case(&c);
    c.pl.R  = 0.6;
    c.pl.L  = 0.25e-3;
    c.pl.Kt = 0.12;
    c.pl.Jm = 4e-5;
    c.pl.N  = 50.0;
    c.cfg.gear_ratio = 50.0f;
    c.cfg.feedback   = MC_FB_MOTOR;
    c.out_ok         = false;
    run(&c, &r, icfg);
    print_res(&r.mc, r.t);
    is_true(r.mc.id.state == MCI_DONE, "bitdi");
    expect_model(&c, &r.mc, 0.05);
    is_true(r.mc.id.res.gear == 0.0f && r.mc.id.res.backlash < 0.0f && r.mc.id.res.out_dir == 0,
            "çıxış encoderi yoxdur: reduksiya / boşluq / OUT_DIR ölçülmür");

    printf("\n[6] yol həddi kiçikdir (3°): gərginlik avtomatik azalır, nəticə yenə alınır\n");
    base_case(&c);
    {
        const mci_config_t small = {0.0f, (float)(3.0 * DEG)};
        run(&c, &r, small);
    }
    print_res(&r.mc, r.t);
    is_true(r.mc.id.state == MCI_DONE, "bitdi");
    expect_model(&c, &r.mc, 0.05);

    printf("\n[7] ISR tezliyi 25 kHz (zaman sabitləri ISR sayından asılı deyil)\n");
    base_case(&c);
    c.cfg.f_isr_hz = 25000.0f;
    c.isr_div      = 4u;
    run(&c, &r, icfg);
    print_res(&r.mc, r.t);
    is_true(r.mc.id.state == MCI_DONE, "bitdi");
    expect_model(&c, &r.mc, 0.05);

    printf("\n[8] xətalar\n");
    base_case(&c);
    c.i_pol = -1.0;
    run(&c, &r, icfg);
    is_true(r.mc.id.state == MCI_FAILED && r.mc.id.err == MCI_E_ISENSE && r.mc.mode == MC_MODE_DISABLED,
            "cərəyan sensorunun polaritəsi tərsdir → MCI_E_ISENSE");
    base_case(&c);
    c.pl.Ts_m = 100.0; /* rotor bərkidilib (tormoz bağlı) */
    c.pl.Tc_m = 100.0;
    run(&c, &r, icfg);
    is_true(r.mc.id.state == MCI_FAILED &&
                (r.mc.id.err == MCI_E_NOMOTION || r.mc.id.err == MCI_E_CURRENT),
            "rotor tərpənmir (tormoz) → MCI_E_NOMOTION / MCI_E_CURRENT");
    printf("          (xəta kodu %u, cərəyan həddi %.1f A keçilmədi: maks. ölçülən aşağıda)\n", r.mc.id.err,
           (double)c.cfg.i_max);
    is_true(r.mc.fault == 0u, "cərəyan i_trip-ə çatmadı (məhdudlaşdırıcı işləyir)");
    base_case(&c);
    c.pl.T_grav = 3.0; /* sürtünmə saxlamır: gərginlik rejimində qol düşür */
    run(&c, &r, icfg);
    is_true(r.mc.id.state == MCI_FAILED && r.mc.id.err == MCI_E_MOVED && r.mc.mode == MC_MODE_DISABLED,
            "qravitasiya sürtünmədən böyükdür, qol öz-özünə düşür → MCI_E_MOVED (ofset / L fazasında)");
    printf("          (%.2f s-də dayandı)\n", r.t);
    base_case(&c);
    c.abort_at = 0.5;
    run(&c, &r, icfg);
    is_true(r.mc.id.state == MCI_FAILED && r.mc.id.err == MCI_E_ABORT && r.mc.mode == MC_MODE_DISABLED &&
                r.mc.duty == 0.0f,
            "mc_disable() ortada → MCI_E_ABORT, körpü söndürülür");
    base_case(&c);
    mc_init(&r.mc, &c.cfg);
    r.mc.fault = MC_FAULT_FOLLOWING;
    is_true(!mc_ident_start(&r.mc, &icfg) && r.mc.id.err == MCI_E_STATE && r.mc.mode == MC_MODE_DISABLED,
            "xəta varkən başlamır → MCI_E_STATE");
    base_case(&c);
    mc_init(&r.mc, &c.cfg);
    r.mc.out_valid = true;
    r.mc.o_init    = true;
    mc_enable(&r.mc, MC_MODE_POSITION);
    is_true(!mc_ident_start(&r.mc, &icfg) && r.mc.mode == MC_MODE_POSITION, "aktiv oynaqda başlamır");
    mc_disable(&r.mc);
    (void)mc_ident_start(&r.mc, &icfg);
    mc_enable(&r.mc, MC_MODE_POSITION);
    is_true(r.mc.mode == MC_MODE_IDENT, "identifikasiya gedərkən mc_enable() onu kəsmir");
    r.mc.cfg.R = 9.0f;
    is_true(mc_reconfigure(&r.mc) == false, "identifikasiya gedərkən mc_reconfigure() rədd edilir");

    printf("\n%d keçdi, %d uğursuz\n", n_ok, n_fail);
    return n_fail == 0 ? 0 : 1;
}
