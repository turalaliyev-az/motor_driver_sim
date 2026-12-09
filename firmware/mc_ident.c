/*
 * mc_ident.c — bax: mc_ident.h. ISR kontekstində işləyir (motor_ctrl-un mc_isr()-i çağırır).
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "motor_ctrl.h"

enum { PH_OFFSET = 0, PH_L, PH_LEVELS, PH_REST, PH_STOP };

/* Sıra: −0.4→−1.0 və +0.4→+1.0 keçidləri eyni istiqamətdədir (boşluq keçidi və ilişmə yoxdur) — ətalət
 * onlardan ölçülür. Birinci səviyyə sınaqdır: ondan sonra gərginliklər plana görə (sürtünmə + sürət payı)
 * seçilir, ona görə hər istiqamətdə üç fərqli sürət alınır. Yol: ən çox ~1 səviyyə qədər bir tərəfə. */
static const float LEVELS[MCI_N_LEVELS] = {0.4f, -0.4f, -1.0f, 0.4f, 1.0f, -0.7f};

#define OFFSET_MS   50u
#define L_WIN       500u  /* ISR: amplitudanın yoxlanma pəncərəsi (20 kHz-də 25 ms) */
#define L_FINAL     4000u /* ISR: L-in ölçülməsi (20 kHz-də 200 ms)        */
#define L_HALF      (MCI_L_PER / 2u) /* ISR: kvadrat dalğanın yarım periodu */
#define RAMP_MS     20u
#define HOLD_MAX_MS 600u
#define SUB_MS      20u
#define E_MS        10u   /* elektrik reqressiyasının bloku, ms */
#define REST_MS     150u
#define STOP_MS     150u
#define T_PLAN      0.3f  /* s: səviyyənin təxmini müddəti (ən azı; birinci səviyyə uzun çəkibsə 1.2× onun) */
#define STEADY_TOL  0.04f /* pəncərədə sürətin düz xətdən meyli (nisbi)                          */
#define SPAN_END    0.04f /* səviyyə bitir: pəncərədə sürət ≤ 4% dəyişir                         */
#define SPAN_USE    0.25f /* yol / vaxt bitəndə pəncərə ≤ 25% dəyişirsə yenə yararlıdır (J·α ilə)   */
#define DEG         0.01745329252f

static inline float sgnf(float x)
{
    return (x > 0.0f) ? 1.0f : ((x < 0.0f) ? -1.0f : 0.0f);
}

/* ---- ən kiçik kvadratlar: normal tənliklər, Jacobi miqyası + qismən pivotlu Gauss ---- */

static void ls_reset(mci_ls_t *s)
{
    memset(s, 0, sizeof *s);
}

static void ls_add(mci_ls_t *s, const float *x, unsigned n, float y)
{
    for (unsigned i = 0u; i < n; i++) {
        for (unsigned j = 0u; j <= i; j++) {
            s->A[i][j] += x[i] * x[j];
        }
        s->b[i] += x[i] * y;
    }
    s->yy += y * y;
    s->n++;
}

static bool ls_solve(const mci_ls_t *s, unsigned n, float *th, float *sse)
{
    float M[MCI_LS_N][MCI_LS_N + 1u];
    float D[MCI_LS_N];
    for (unsigned i = 0u; i < n; i++) {
        D[i] = sqrtf(s->A[i][i]);
        if (!(D[i] > 0.0f)) {
            return false; /* regressor heç dəyişməyib */
        }
    }
    for (unsigned i = 0u; i < n; i++) {
        for (unsigned j = 0u; j < n; j++) {
            M[i][j] = ((j <= i) ? s->A[i][j] : s->A[j][i]) / (D[i] * D[j]);
        }
        M[i][n] = s->b[i] / D[i];
    }
    for (unsigned c = 0u; c < n; c++) {
        unsigned p = c;
        for (unsigned r = c + 1u; r < n; r++) {
            if (fabsf(M[r][c]) > fabsf(M[p][c])) {
                p = r;
            }
        }
        if (fabsf(M[p][c]) < 1e-5f) {
            return false; /* regressorlar asılıdır: həyəcan kifayət deyil */
        }
        if (p != c) {
            for (unsigned j = 0u; j <= n; j++) {
                const float t = M[c][j];
                M[c][j]       = M[p][j];
                M[p][j]       = t;
            }
        }
        for (unsigned r = c + 1u; r < n; r++) {
            const float f = M[r][c] / M[c][c];
            for (unsigned j = c; j <= n; j++) {
                M[r][j] -= f * M[c][j];
            }
        }
    }
    for (unsigned c = n; c-- > 0u;) {
        float acc = M[c][n];
        for (unsigned j = c + 1u; j < n; j++) {
            acc -= M[c][j] * th[j];
        }
        th[c] = acc / M[c][c];
    }
    float e = s->yy;
    for (unsigned i = 0u; i < n; i++) {
        th[i] /= D[i];
        e -= th[i] * s->b[i];
    }
    if (sse != NULL) {
        *sse = (e > 0.0f) ? e : 0.0f;
    }
    return true;
}

/* ------------------------------------------------------------------------- */

static int32_t raw_m(const mc_t *m)
{
    return m->m_count * (int32_t)m->cfg.motor_dir; /* encoderin öz istiqaməti */
}

static void finish(mc_t *m, uint8_t err)
{
    mci_t *d    = &m->id;
    d->state    = (err == MCI_OK) ? (uint8_t)MCI_DONE : (uint8_t)MCI_FAILED;
    d->err      = err;
    d->progress = 100u;
    m->mode     = MC_MODE_DISABLED;
    m->duty     = 0.0f;
    m->v_out    = 0.0f;
}

void mci_stop(mc_t *m, uint8_t err)
{
    if (m->id.state == MCI_RUNNING) {
        finish(m, err);
    }
}

static uint16_t ms_blk(const mci_t *d, uint32_t ms)
{
    const float n = (float)ms * 1e-3f / d->tb + 0.5f;
    return (n < 1.0f) ? 1u : (uint16_t)n;
}

/* sabit pəncərənin müddəti, s */
static float wsec(const mci_t *d)
{
    return (float)(MCI_SUB * d->nb_sub) * d->tb;
}

/* Səviyyənin ortalamaları pəncərənin son MCI_SUB − W_SKIP alt-blokundandır: sabitlik meyarı (±4%) keçidin
 * eksponensial quyruğunu (τ = J·R/Kt²) birinci alt-blokda buraxır — o, ortalama cərəyanı sürətə mütənasib
 * şişirdir (b yuxarı sürüşür) və xətti uzatma pəncərənin əvvəlində sürəti 1–2% artıq verir (J aşağı).
 * Birinci alt-blok keçidə (impulsa) aid edilir. */
#define W_SKIP 1u
static float ssec(const mci_t *d)
{
    return (float)((MCI_SUB - W_SKIP) * d->nb_sub) * d->tb;
}

bool mc_ident_start(mc_t *m, const mci_config_t *cfg)
{
    mci_t *d = &m->id;
    if (m->mode != MC_MODE_DISABLED || m->fault != 0u) {
        d->state = MCI_FAILED;
        d->err   = MCI_E_STATE;
        return false;
    }
    const mci_config_t cc = *cfg; /* cfg m->id.cfg-in özü ola bilər */
    memset(d, 0, sizeof *d);
    d->cfg = cc;
    if (!(d->cfg.travel > 0.0f)) {
        d->cfg.travel = MCI_TRAVEL_DEFAULT;
    }
    d->res.backlash = -1.0f;
    d->c_m_start    = raw_m(m);
    d->c_o_start    = m->o_count;
    d->b_cm0        = raw_m(m);
    d->n_ms         = (uint32_t)(1e-3f / m->ts_isr + 0.5f);
    d->tb           = m->ts_pos; /* blok = mövqe tiki (adətən 1 ms) */
    d->nb_ramp      = ms_blk(d, RAMP_MS);
    d->nb_hold      = ms_blk(d, HOLD_MAX_MS);
    d->nb_sub       = ms_blk(d, SUB_MS);
    d->nb_e         = ms_blk(d, E_MS);
    d->state        = MCI_RUNNING;
    d->phase        = PH_OFFSET;
    m->mode         = MC_MODE_IDENT;
    m->duty         = 0.0f;
    m->v_out        = 0.0f;
    m->ci           = 0.0f;
    m->vi           = 0.0f;
    return true;
}

/* ---- səviyyələr ---- */

static void sub_open(mci_t *d, int32_t cm, int32_t co)
{
    mci_sub_t *s = &d->sub[d->sub_w];
    memset(s, 0, sizeof *s);
    s->c_m0 = cm;
    s->c_o0 = co;
}

static void block_reset(mc_t *m, float i)
{
    mci_t *d = &m->id;
    d->b_v   = 0.0f;
    d->b_i   = 0.0f;
    d->b_sgn = 0.0f;
    d->b_n   = 0u;
    d->b_i0  = i;
    d->b_cm0 = raw_m(m);
}

static void level_open(mc_t *m)
{
    mci_t *d    = &m->id;
    d->lv_S_i   = 0.0f;
    d->lv_S_sgn = 0.0f;
    d->lv_S_w   = 0.0f;
    d->lv_T     = 0.0f;
    d->lv_cm0   = raw_m(m);
    d->sub_w    = 0u;
    d->sub_cnt  = 0u;
    d->blk      = 0u;
    d->lim_ms   = 0u;
    d->limiting = false;
    d->v_start  = d->v_cmd;
    sub_open(d, raw_m(m), m->o_count);
    memset(&d->lev[d->lv], 0, sizeof d->lev[d->lv]);
}

/* faza (yenidən) başlayır: sayğacların başlanğıcı, elektrik reqressiyası */
static void levels_begin(mc_t *m, float i)
{
    mci_t *d     = &m->id;
    d->phase     = PH_LEVELS;
    d->lv        = 0u;
    d->o_ok      = m->out_valid;
    d->c_m_start = raw_m(m);
    d->c_o_start = m->o_count;
    d->last_ap   = 0.0f;
    d->v_back    = 0.0f;
    ls_reset(&d->ls_e);
    block_reset(m, i);
    level_open(m);
}

/* Pəncərə = halqadakı son MCI_SUB tam alt-blok (açıq olandan sonrakı ən köhnədir). */
static const mci_sub_t *win(const mci_t *d, unsigned j)
{
    return &d->sub[(d->sub_w + 1u + j) % (MCI_SUB + 1u)];
}

/* Pəncərə yararlıdırmı: motor ≥ 20 sayğac gedib, işarə dəyişmir, alt-blok sürətləri düz xəttə yaxındır
 * (orta + təcil; təcil sonra J·α ilə nəzərə alınır), sürət pəncərədə ≤ span dəyişir. Çıxış encoderi varsa
 * çıxış da motorla mütənasib hərəkət etməlidir: boşluq keçidi (çıxış durur) və yükün geri qalması rədd edilir. */
static bool window_eval(const mc_t *m, bool strict, float *wm_out, float *am_out)
{
    const float span = strict ? SPAN_END : SPAN_USE;
    const mci_t *d = &m->id;
    if (d->sub_cnt < MCI_SUB) {
        return false;
    }
    const float rm = m->rad_per_cnt_m;
    const float ts = (float)d->nb_sub * d->tb;
    float       w[MCI_SUB], t[MCI_SUB], wm = 0.0f, im = 0.0f;
    for (unsigned j = 0u; j < MCI_SUB; j++) {
        const mci_sub_t *s = win(d, j);
        w[j]               = (float)(s->c_m1 - s->c_m0) * rm / ((float)s->n * d->tb);
        t[j]               = ((float)j - 0.5f * (float)(MCI_SUB - 1u)) * ts;
        wm += w[j];
        im += s->S_i / (float)s->n;
    }
    wm /= (float)MCI_SUB;
    im /= (float)MCI_SUB;
    float am = 0.0f, ai = 0.0f, stt = 0.0f;
    for (unsigned j = 0u; j < MCI_SUB; j++) {
        const mci_sub_t *s = win(d, j);
        am += t[j] * (w[j] - wm);
        ai += t[j] * (s->S_i / (float)s->n - im);
        stt += t[j] * t[j];
    }
    am /= stt;
    ai /= stt;
    /* bitmə şərti: cərəyan da sabitdir. Çıxış encoderi olmayanda boşluq keçidini yalnız bu göstərir:
     * motor yalnız öz sürtünməsi ilə fırlanır, sürət az dəyişir, cərəyan isə kəskin */
    if (strict && fabsf(ai) * wsec(d) > 0.1f * fabsf(im) + 0.005f * m->cfg.i_max) {
        return false;
    }
    /* ortalamaların alt-blokları ayrıca: boşluq keçidi pilləli cərəyan verir (yalnız motorun sürtünməsi → tam
     * yük), xətti meyl onu pəncərənin kənarında az göstərir */
    if (strict) {
        float i3 = 0.0f, di = 0.0f;
        for (unsigned j = W_SKIP; j < MCI_SUB; j++) {
            i3 += win(d, j)->S_i / (float)win(d, j)->n;
        }
        i3 /= (float)(MCI_SUB - W_SKIP);
        for (unsigned j = W_SKIP; j < MCI_SUB; j++) {
            di = fmaxf(di, fabsf(win(d, j)->S_i / (float)win(d, j)->n - i3));
        }
        if (di > 0.05f * fabsf(i3) + 0.003f * m->cfg.i_max) {
            return false;
        }
    }
    float dev  = 0.0f;
    bool  same = true;
    for (unsigned j = 0u; j < MCI_SUB; j++) {
        dev  = fmaxf(dev, fabsf(w[j] - wm - am * t[j]));
        same = same && (w[j] * wm > 0.0f);
    }
    const mci_sub_t *first  = win(d, 0u);
    const mci_sub_t *last   = win(d, MCI_SUB - 1u);
    const float      quant  = 2.0f * rm / ts; /* ±1 sayğac / alt-blok */
    const float      nm     = (float)(last->c_m1 - first->c_m0);
    *wm_out                 = wm;
    *am_out                 = am;
    if (!(fabsf(nm) >= 20.0f && same && dev <= STEADY_TOL * fabsf(wm) + quant &&
          fabsf(am) * wsec(d) <= span * fabsf(wm) + quant)) {
        return false;
    }
    if (d->o_ok) {
        const float no = (float)(last->c_o1 - first->c_o0);
        if (fabsf(no) < 10.0f) {
            return false; /* çıxış durur: boşluq daxilindədir və ya çıxış encoderi işləmir */
        }
        const float r = no / nm;
        for (unsigned j = 0u; j < MCI_SUB; j++) {
            const mci_sub_t *s  = win(d, j);
            const float      eo = r * (float)(s->c_m1 - s->c_m0);
            if (fabsf((float)(s->c_o1 - s->c_o0) - eo) > 0.1f * fabsf(eo) + 3.0f) {
                return false;
            }
        }
    }
    return true;
}

/* Səviyyəni bağla: sabit pəncərənin ortalamaları və keçid hissəsinin inteqralları. Qaytarır: sabit idimi */
static bool level_close(mc_t *m)
{
    mci_t       *d = &m->id;
    mci_level_t *L = &d->lev[d->lv];
    float        wm, am;
    if (!window_eval(m, false, &wm, &am)) {
        return false;
    }
    const float rm = m->rad_per_cnt_m;
    const float ro = m->rad_per_cnt_o;
    const float ts = (float)d->nb_sub * d->tb;
    float       isum = 0.0f, thm = 0.0f, tho = 0.0f, nsum = 0.0f;
    float       tS_i = 0.0f, tS_sgn = 0.0f, tS_w = 0.0f, tT = 0.0f;
    for (unsigned j = W_SKIP; j < MCI_SUB; j++) {
        const mci_sub_t *s = win(d, j);
        isum += s->S_i;
        thm += s->S_th_m;
        tho += s->S_th_o;
        nsum += (float)s->n;
        tS_i += s->S_i * d->tb;
        tS_sgn += s->S_sgnw;
        tS_w += s->S_w;
        tT += (float)s->n * d->tb;
    }
    /* təcil: alt-blokların orta mövqelərinin ikinci fərqi — kvadratik hərəkətdə dəqiqdir (intervalın ortası
     * θ(mərkəz) + a·ts²/24-dür, sabit hissə çıxır) və hər alt-blokda ~20 nümunə encoderin kvantını ortalayır.
     * Sürətlərin meyli isə 4 sayğacın kvantından ±10 rad/s²-ə qədər səhv verir (ağır yükdə J·α ~ Tc-nin 15%-i). */
    _Static_assert(MCI_SUB - W_SKIP == 3u, "ikinci fərq 3 alt-blok üçündür");
    const mci_sub_t *first = win(d, W_SKIP);
    const mci_sub_t *mid   = win(d, W_SKIP + 1u);
    const mci_sub_t *last  = win(d, MCI_SUB - 1u);
    const mci_sub_t *open  = &d->sub[d->sub_w];
    L->steady              = true;
    L->w_ss                = (float)(last->c_m1 - first->c_m0) * rm / tT; /* dəqiq orta sürət */
    L->a_ss = (last->S_th_m / (float)last->n - 2.0f * mid->S_th_m / (float)mid->n + first->S_th_m / (float)first->n) *
              rm / (ts * ts);
    L->i_ss = isum / nsum;
    L->th_m  = thm / nsum * rm;
    L->th_o  = tho / nsum * ro;
    L->dth_m = (float)(last->c_m1 - first->c_m0) * rm;
    L->dth_o = (float)(last->c_o1 - first->c_o0) * ro;
    /* keçid = bütün səviyyə − sabit pəncərə − ondan sonrakı açıq alt-blok */
    L->S_i   = d->lv_S_i - tS_i - open->S_i * d->tb;
    L->S_sgn = d->lv_S_sgn - tS_sgn - open->S_sgnw;
    L->S_w   = d->lv_S_w - tS_w - open->S_w;
    L->T     = d->lv_T - tT - (float)open->n * d->tb;
    return true;
}

/* Hesablama ISR-də, hər tikdə bir mərhələ (~1.5 k dövr): bütöv halda ~6 k dövr (~36 µs, 168 MHz) 1 ms-lik
 * CAN tiki ilə eyni perioda düşəndə 50 µs-ə sığmır, ISR gecikməsi sayılardı. Mərhələlər (d->sv_stage):
 * 0 — elektrik, 1…3 — mexanikanın iterasiyaları, 4 — reduksiya / boşluq və nəticə. Çıxış bu vaxt 0 V-dur. */

/* 1. elektrik: v − L·di/dt = R·i + Ke_raw·ω_raw + Vd·sgn(i). false = bitdi (xəta) */
static bool solve_elec(mc_t *m)
{
    mci_t        *d = &m->id;
    mci_result_t *r = &d->res;
    float         th[MCI_LS_N], sse = 0.0f;
    if (d->ls_e.n < 40u || !ls_solve(&d->ls_e, 3u, th, &sse)) {
        finish(m, MCI_E_FIT);
        return false;
    }
    r->R       = th[0];
    r->Vd      = th[2];
    r->fit_rms = sqrtf(sse / (float)d->ls_e.n);
    if (r->R <= 0.0f) {
        finish(m, MCI_E_ISENSE);
        return false;
    }
    const float ke_raw = th[1];
    if (!(fabsf(ke_raw) > 1e-6f) || r->fit_rms > 0.2f * d->v_full) {
        finish(m, MCI_E_FIT);
        return false;
    }
    r->Kt        = fabsf(ke_raw);
    r->motor_dir = (int8_t)sgnf(ke_raw); /* xam encoder → həqiqi istiqamət */
    d->sv_J      = 0.0f;
    return true;
}

/* sabit səviyyələr: hər istiqamətdə neçə, ardıcıl eyni istiqamətli cüt neçə */
static void count_levels(const mci_t *d, float sd, unsigned *npos, unsigned *nneg, unsigned *nclean)
{
    *npos = *nneg = *nclean = 0u;
    for (unsigned k = 0u; k < MCI_N_LEVELS; k++) {
        const mci_level_t *L = &d->lev[k];
        if (!L->steady) {
            continue;
        }
        *npos += (L->w_ss * sd > 0.0f) ? 1u : 0u;
        *nneg += (L->w_ss * sd < 0.0f) ? 1u : 0u;
        if (k > 0u && d->lev[k - 1u].steady && L->w_ss * d->lev[k - 1u].w_ss > 0.0f) {
            (*nclean)++;
        }
    }
}

/* 2. mexanika (motor valında, həqiqi istiqamət), növbəli iterasiya (J = 0-dan, 3 dəfə, hər tikdə biri):
 *    sürtünmə — pəncərələrdən:  Kt·ī − J·α = Tc·sgn ω + b·ω + Tg
 *    ətalət — keçidlərdən (impuls, Δω² çəkisi ilə):
 *        J·(ω_başlanğıc − ω_son) = ∫(Kt·i − Tc·sgn ω − b·ω − Tg) dt
 *    Keçidlərdən yalnız eyni istiqamətlilər götürülür (boşluq keçidi və ilişmə impulsu təhrif edir);
 *    belə keçid yoxdursa, hamısı. false = bitdi (xəta) */
static bool solve_mech(mc_t *m)
{
    mci_t        *d  = &m->id;
    mci_result_t *r  = &d->res;
    const float   sd = (float)r->motor_dir;
    const float   J  = d->sv_J;
    float         th[MCI_LS_N];
    unsigned      npos, nneg, nclean;
    count_levels(d, sd, &npos, &nneg, &nclean);
    r->n_steady = (uint8_t)(npos + nneg);
    if (npos == 0u || nneg == 0u) {
        finish(m, MCI_E_STEADY);
        return false;
    }
    mci_ls_t f3, f2;
    ls_reset(&f3);
    ls_reset(&f2);
    for (unsigned k = 0u; k < MCI_N_LEVELS; k++) {
        const mci_level_t *L = &d->lev[k];
        if (!L->steady) {
            continue;
        }
        const float w     = L->w_ss * sd;
        const float y     = r->Kt * L->i_ss - J * L->a_ss * sd;
        const float x3[3] = {sgnf(w), w, 1.0f};
        const float x2[2] = {sgnf(w), 1.0f};
        ls_add(&f3, x3, 3u, y);
        ls_add(&f2, x2, 2u, y);
    }
    if (npos + nneg >= 4u && ls_solve(&f3, 3u, th, NULL) && th[1] >= 0.0f) {
        r->Tc = th[0];
        r->b  = th[1];
        r->Tg = th[2];
    } else if (ls_solve(&f2, 2u, th, NULL)) { /* az səviyyə və ya b < 0 (səs-küy): özlüsüz */
        r->Tc = th[0];
        r->b  = 0.0f;
        r->Tg = th[1];
    } else {
        finish(m, MCI_E_STEADY);
        return false;
    }
    float num = 0.0f, den = 0.0f;
    for (unsigned k = 1u; k < MCI_N_LEVELS; k++) {
        const mci_level_t *L = &d->lev[k];
        const mci_level_t *P = &d->lev[k - 1u];
        if (!L->steady || !P->steady || (nclean > 0u && !(L->w_ss * P->w_ss > 0.0f))) {
            continue;
        }
        const float w0 = (P->w_ss + P->a_ss * 0.5f * ssec(d)) * sd; /* əvvəlki pəncərənin sonu */
        const float w1 = (L->w_ss - L->a_ss * 0.5f * ssec(d)) * sd; /* bu pəncərənin əvvəli   */
        const float im = r->Kt * L->S_i - (r->Tc * L->S_sgn + r->b * L->S_w) * sd - r->Tg * L->T;
        num += (w1 - w0) * im;
        den += (w1 - w0) * (w1 - w0);
    }
    if (!(den > 0.0f) || !(num > 0.0f)) {
        finish(m, MCI_E_FIT); /* ardıcıl iki sabit səviyyə yoxdur və ya impuls ziddiyyətlidir */
        return false;
    }
    d->sv_J = num / den;
    r->J    = d->sv_J;
    return true;
}

static void solve_gear(mc_t *m)
{
    mci_t        *d  = &m->id;
    mci_result_t *r  = &d->res;
    const float   sd = (float)r->motor_dir;
    float         th[MCI_LS_N];
    unsigned      npos, nneg, nclean;
    count_levels(d, sd, &npos, &nneg, &nclean);

    /* 4. reduksiya, çıxış encoderinin istiqaməti, boşluq (çıxış encoderi ilə):
     *    pəncərələrin orta mövqeləri:  θm·sd = N·od·θo + c±  (c± — istiqamətə görə: boşluğun tərəfi + burulma)
     *    N = |N·od|,  boşluq = (c+ − c−)/N.  Bir istiqamətdə < 2 pəncərə varsa N = Σ|Δθm| / Σ|Δθo|. */
    if (d->o_ok) {
        float    sm = 0.0f, so = 0.0f, dir = 0.0f;
        mci_ls_t g;
        ls_reset(&g);
        for (unsigned k = 0u; k < MCI_N_LEVELS; k++) {
            const mci_level_t *L = &d->lev[k];
            if (!L->steady) {
                continue;
            }
            sm += fabsf(L->dth_m);
            so += fabsf(L->dth_o);
            dir += L->dth_o * sgnf(L->dth_m * sd);
            const bool  pos  = L->w_ss * sd > 0.0f;
            const float x[3] = {L->th_o, pos ? 1.0f : 0.0f, pos ? 0.0f : 1.0f};
            ls_add(&g, x, 3u, L->th_m * sd);
        }
        if (so > 0.0f && fabsf(dir) > 0.5f * so) {
            const float od = sgnf(dir);
            const float Nt = sm / so;
            if (npos + nneg >= 3u && ls_solve(&g, 3u, th, NULL) && th[0] * od > 0.5f * Nt && th[0] * od < 2.0f * Nt) {
                r->gear     = th[0] * od;
                r->backlash = fmaxf((th[1] - th[2]) / r->gear, 0.0f);
            } else {
                r->gear = Nt;
                float    dp = 0.0f, dn = 0.0f;
                unsigned np = 0u, nn = 0u;
                for (unsigned k = 0u; k < MCI_N_LEVELS; k++) {
                    const mci_level_t *L = &d->lev[k];
                    if (!L->steady) {
                        continue;
                    }
                    const float dd = L->th_m * sd / Nt - L->th_o * od;
                    if (L->w_ss * sd > 0.0f) {
                        dp += dd;
                        np++;
                    } else {
                        dn += dd;
                        nn++;
                    }
                }
                if (np > 0u && nn > 0u) {
                    r->backlash = fmaxf(dp / (float)np - dn / (float)nn, 0.0f);
                }
            }
            r->out_dir = (int8_t)od;
        }
    }
}

static void solve_step(mc_t *m)
{
    mci_t *d = &m->id;
    if (d->sv_stage == 0u) {
        if (!solve_elec(m)) {
            return;
        }
    } else if (d->sv_stage <= 3u) {
        if (!solve_mech(m)) {
            return;
        }
    } else {
        solve_gear(m);
        finish(m, MCI_OK);
        return;
    }
    d->sv_stage++;
}

/* ---- 1 ms blok (səviyyələr fazası) ---- */

static void block_close(mc_t *m, float i_last)
{
    mci_t        *d  = &m->id;
    const float   Tb = (float)d->b_n * m->ts_isr;
    const int32_t c  = raw_m(m);
    const float   w  = (float)(c - d->b_cm0) * m->rad_per_cnt_m / Tb; /* bloktakı dəqiq orta sürət */
    const float   v  = d->b_v / (float)d->b_n;
    const float   i  = d->b_i / (float)d->b_n;
    const float   s  = d->b_sgn / (float)d->b_n;

    /* elektrik: E_MS ms-lik bloklar (orta qiymətlər xətti tənlik üçün dəqiqdir; 1 ms-də encoderin ±1 sayğacı
     * sürəti çox küyləndirir və R-i sürüşdürür). Fazanın ilk 2 ms-i (L fazasından keçid) atılır. */
    if (d->blk < 2u && d->lv == 0u) {
        d->e_v = d->e_i = d->e_s = d->e_T = 0.0f;
        d->e_n   = 0u;
        d->e_i0  = i_last;
        d->e_cm0 = c;
    } else {
        d->e_v += v * Tb;
        d->e_i += i * Tb;
        d->e_s += s * Tb;
        d->e_T += Tb;
        if (++d->e_n >= d->nb_e) {
            const float x[3] = {d->e_i / d->e_T, (float)(c - d->e_cm0) * m->rad_per_cnt_m / d->e_T, d->e_s / d->e_T};
            ls_add(&d->ls_e, x, 3u, d->e_v / d->e_T - d->Lh * (i_last - d->e_i0) / d->e_T);
            d->e_v = d->e_i = d->e_s = d->e_T = 0.0f;
            d->e_n   = 0u;
            d->e_i0  = i_last;
            d->e_cm0 = c;
        }
    }
    d->lv_S_i += i * Tb;
    d->lv_S_sgn += sgnf(w) * Tb;
    d->lv_S_w += w * Tb;
    d->lv_T += Tb;
    if (!m->out_valid) {
        d->o_ok = false;
    }

    mci_sub_t *sb = &d->sub[d->sub_w];
    sb->S_i += i;
    sb->S_sgnw += sgnf(w) * Tb;
    sb->S_w += w * Tb;
    sb->S_th_m += (float)(c - d->c_m_start);
    sb->S_th_o += (float)(m->o_count - d->c_o_start);
    sb->n++;
    if (sb->n >= d->nb_sub) {
        sb->c_m1 = c;
        sb->c_o1 = m->o_count;
        d->sub_w = (uint8_t)((d->sub_w + 1u) % (MCI_SUB + 1u));
        if (d->sub_cnt < MCI_SUB) {
            d->sub_cnt++;
        }
        sub_open(d, c, m->o_count);
    }

    if (d->limiting && fabsf(w) < 2.0f * m->rad_per_cnt_m / d->tb) {
        d->lim_ms++;
    }
    d->blk++;
}

/* çıxış valının başlanğıcdan yolu, rad (çıxış encoderi olmayanda: motor / konfiqurasiyadakı GEAR) */
static float excursion(const mc_t *m, bool use_out)
{
    const mci_t *d = &m->id;
    if (use_out) {
        return fabsf((float)(m->o_count - d->c_o_start)) * m->rad_per_cnt_o;
    }
    return fabsf((float)(raw_m(m) - d->c_m_start)) * m->rad_per_cnt_m / fmaxf(m->cfg.gear_ratio, 1.0f);
}

/* səviyyənin sonu: sürət sabitləşdi, vaxt bitdi və ya yol həddi (uzaqlaşarkən) */
static bool level_over(mc_t *m)
{
    mci_t *d = &m->id;
    if (d->blk >= (uint32_t)d->nb_ramp + d->nb_hold) {
        return true;
    }
    const float ap   = excursion(m, d->o_ok);
    const bool  away = ap > d->last_ap;
    d->last_ap       = ap;
    if (d->blk > d->nb_ramp && ap > d->cfg.travel && away) {
        return true;
    }
    float wm, am;
    /* alt-blok yenicə bağlanıb (açıq olan boşdur), pəncərə tam rampadan sonradır, sürət sabitdir */
    return d->sub[d->sub_w].n == 0u && d->blk >= (uint32_t)d->nb_ramp + MCI_SUB * d->nb_sub &&
           window_eval(m, true, &wm, &am);
}

static void level_next(mc_t *m)
{
    mci_t      *d     = &m->id;
    const bool  st    = level_close(m);
    const float moved = fabsf((float)(raw_m(m) - d->lv_cm0));
    if (d->lv == 0u && !st) {
        if (moved < 10.0f) {
            finish(m, (float)d->lim_ms * d->tb > 0.05f ? (uint8_t)MCI_E_CURRENT : (uint8_t)MCI_E_NOMOTION);
            return;
        }
        if (d->retries < 3u) { /* çox sürətli: gərginliyi yarıya endir, dayan, yenidən */
            d->retries++;
            d->v_full *= 0.5f;
            d->phase   = PH_REST;
            d->k       = 0u;
            d->v_start = d->v_cmd;
            return;
        }
        finish(m, MCI_E_STEADY);
        return;
    }
    if (d->lv == 0u) {
        /* Növbəti səviyyələrin planı: v = ±(R·i_f + Ke·|pay|·ω_max). Sürət gərginliyə mütənasib deyil
         * (sürtünmə gərginliyi R·i_f), ona görə birinci səviyyədən Ke və i_f təxmin edilir. ω_max: ən sürətli
         * səviyyənin yolu T_PLAN-da həddin 80%-ni keçməsin. */
        const mci_level_t *L0 = &d->lev[0];
        const float        tp = fmaxf(T_PLAN, 1.2f * (float)d->blk * d->tb); /* ağır yük: səviyyə uzun çəkir */
        const float        V0 = LEVELS[0] * d->v_full;
        const float        vf = fmaxf(d->Rh, 0.0f) * fabsf(L0->i_ss);
        const float        ke = (V0 - vf) / fabsf(L0->w_ss);
        float              N  = m->cfg.gear_ratio;
        if (d->o_ok && fabsf(L0->dth_o) > 0.0f) {
            N = fabsf(L0->dth_m / L0->dth_o); /* ölçülmüş reduksiya (konfiqurasiya səhv ola bilər) */
        }
        if (ke > 0.0f && vf < V0) {
            const float w_max = fminf(0.8f * d->cfg.travel / tp * N, (d->v_full - vf) / ke);
            d->v_fric         = vf;
            d->v_emf          = ke * w_max;
        }
    }
    d->lv++;
    d->progress = (uint8_t)(20u + 75u * d->lv / MCI_N_LEVELS);
    if (d->lv >= MCI_N_LEVELS) {
        d->phase    = PH_STOP;
        d->sv_stage = 0u;
        d->k        = 0u;
        d->v_start  = d->v_cmd;
        return;
    }
    /* əvvəlki pəncərədən sonrakı yarımçıq alt-blok növbəti keçidin əvvəlidir */
    const mci_sub_t open = d->sub[d->sub_w];
    level_open(m);
    d->lv_S_i   = open.S_i * d->tb;
    d->lv_S_sgn = open.S_sgnw;
    d->lv_S_w   = open.S_w;
    d->lv_T     = (float)open.n * d->tb;
}

/* gərginliyi RAMP_MS-də v_start-dan sıfıra endir */
static float ramp_down(const mci_t *d)
{
    const float n = (float)(RAMP_MS * d->n_ms);
    return ((float)d->k < n) ? d->v_start * (1.0f - (float)d->k / n) : 0.0f;
}

/* ---- L: ortalanmış period üzrə ikinci fərq reqressiyası ----
 * ZOH ilə dəqiq diskret model: i_k = φ·i_{k−1} + β·v_{k−D} (+ yavaş dəyişən əks-EHQ / ofset), φ = e^{−R·Ts/L},
 * β = (1 − φ)/R. İkinci fərq: Δ²i_k = (φ − 1)·Δi_{k−1} + Σ_j β_j·Δv_{k−j}  (D = 0…2 ISR — PWM-in yüklənmə anı).
 * Ofset və əks-EHQ çıxır; ölü vaxt da çıxır, çünki cərəyanın işarəsini dəyişdiyi nümunələr atılır.
 * L = Ts·c / (Σβ·ln(1 + c)),  c = φ − 1   (R·Ts/L kiçik olanda L ≈ Ts/Σβ),  R = −c/Σβ (planlama üçün).
 * Σβ < 0: sensor tərsdir. */
static uint8_t l_solve(const mc_t *m, float *L_out, float *R_out)
{
    const mci_t *d = &m->id;
    const unsigned P = MCI_L_PER;
    float          a[MCI_L_PER], v[MCI_L_PER], lo = 1e9f, hi = -1e9f;
    for (unsigned p = 0u; p < P; p++) {
        if (d->l_n[p] == 0u) {
            return MCI_E_L;
        }
        a[p] = d->l_i[p] / (float)d->l_n[p];
        v[p] = d->l_v[p] / (float)d->l_n[p];
        lo   = fminf(lo, a[p]);
        hi   = fmaxf(hi, a[p]);
    }
    const float mg = fmaxf(0.01f * m->cfg.i_max, 0.05f * (hi - lo)); /* sıfır ətrafı atılır */
    mci_ls_t    s3, s2; /* gecikmə kranları: 0…2 və 0…1 ISR */
    ls_reset(&s3);
    ls_reset(&s2);
    for (unsigned p = 0u; p < P; p++) {
        const float i0 = a[p], i1 = a[(p + P - 1u) % P], i2 = a[(p + P - 2u) % P];
        if (!((i0 > mg && i1 > mg && i2 > mg) || (i0 < -mg && i1 < -mg && i2 < -mg))) {
            continue;
        }
        const float v0 = v[p], v1 = v[(p + P - 1u) % P], v2 = v[(p + P - 2u) % P], v3 = v[(p + P - 3u) % P];
        const float x3[4] = {v0 - v1, v1 - v2, v2 - v3, i1 - i2};
        const float x2[3] = {v0 - v1, v1 - v2, i1 - i2};
        ls_add(&s3, x3, 4u, i0 - 2.0f * i1 + i2);
        ls_add(&s2, x2, 3u, i0 - 2.0f * i1 + i2);
    }
    /* sürətli sönən cərəyanda 3-cü kranın nümunələri sıfır keçidinə düşür (atılır): onda 2 kran */
    float      th[4], g, c;
    const bool t3 = s3.A[2][2] > 1e-3f * s3.A[0][0];
    if (t3 && s3.n >= 6u && ls_solve(&s3, 4u, th, NULL)) {
        g = th[0] + th[1] + th[2];
        c = th[3];
    } else if (s2.n >= 5u && ls_solve(&s2, 3u, th, NULL)) {
        g = th[0] + th[1];
        c = th[2];
    } else {
        return MCI_E_L;
    }
    if (g < 0.0f) {
        return MCI_E_ISENSE; /* cərəyan gərginliyin əksinə dəyişir: sensorun polaritəsi tərsdir */
    }
    float L = m->ts_isr / g;
    if (c < -1e-4f && c > -0.95f) {
        L *= c / logf(1.0f + c);
    }
    if (!(L > 1e-6f && L < 1.0f)) {
        return MCI_E_L;
    }
    *L_out = L;
    *R_out = -c / g; /* β = (1 − φ)/R */
    return MCI_OK;
}

/* Oynaq özbaşına hərəkət edir: moment verilməyən fazalarda (ofset, L) 0.1·travel, səviyyələrdə və dayanmada
 * 1.5·travel (gərginlik rejimində qravitasiyanı saxlamaq olmur — qol düşür). */
static bool self_moved(const mc_t *m)
{
    const mci_t *d = &m->id;
    if (d->phase == PH_OFFSET || d->phase == PH_L) {
        float dm = excursion(m, false);
        if (m->out_valid) {
            dm = fmaxf(dm, excursion(m, true));
        }
        return dm > 0.1f * d->cfg.travel;
    }
    return excursion(m, d->o_ok) > 1.5f * d->cfg.travel;
}

/* ---- ISR ---- */

float mci_isr(mc_t *m, bool tick_ms)
{
    mci_t             *d    = &m->id;
    const mc_config_t *c    = &m->cfg;
    const float        Ts   = m->ts_isr;
    const float        vbus = m->vbus;
    const float        i    = m->i_meas - d->i_off;

    if (self_moved(m)) {
        finish(m, MCI_E_MOVED);
        return 0.0f;
    }
    switch (d->phase) {
    case PH_OFFSET:
        /* 0 V-da qalıq cərəyan. Rotor fırlanırsa (tormoz açılanda yük boşluqda düşür, zərbə) əks-EHQ cərəyanı
         * ofseti pozur: hərəkət olanda pəncərə yenidən başlayır; 10 pəncərə ərzində dayanmırsa — MCI_E_MOVED */
        d->v_cmd = 0.0f;
        if (abs(raw_m(m) - d->b_cm0) > 2) {
            d->b_cm0 = raw_m(m);
            d->b_i   = 0.0f;
            d->b_n   = 0u;
            d->k     = 0u;
        }
        if (++d->k_off > 10u * OFFSET_MS * d->n_ms) {
            finish(m, MCI_E_MOVED);
            return 0.0f;
        }
        d->b_i += m->i_meas;
        d->b_n++;
        if (++d->k >= OFFSET_MS * d->n_ms) {
            d->i_off        = d->b_i / (float)d->b_n;
            d->res.i_offset = d->i_off;
            d->v_full       = (d->cfg.v_max > 0.0f) ? d->cfg.v_max : fminf(0.25f * vbus, 6.0f);
            d->v_full       = fminf(d->v_full, 0.9f * c->duty_max * vbus);
            d->v_lamp       = fmaxf(0.02f * vbus, 0.2f);
            d->phase        = PH_L;
            d->k            = 0u;
            d->i_lo         = 1e9f;
            d->i_hi         = -1e9f;
            d->progress     = 5u;
        }
        break;

    case PH_L: {
        /* sinxron ortalama: indeks elə sürüşdürülüb ki, halqanın birləşmə yeri cərəyanın sıfır keçidinə düşsün */
        if (d->k >= 2u * L_HALF) {
            const unsigned p = (d->k + 1u) % MCI_L_PER;
            d->l_i[p] += i;
            d->l_v[p] += d->v_app;
            d->l_n[p]++;
            d->i_lo = fminf(d->i_lo, i);
            d->i_hi = fmaxf(d->i_hi, i);
        }
        d->k++;
        bool restart = false;
        if (fabsf(i) > 0.9f * c->i_max) {
            d->v_lamp *= 0.5f; /* induktivlik gözləniləndən çox kiçikdir */
            restart = true;
        } else if (d->k == L_WIN && d->i_hi - d->i_lo < 0.3f * c->i_max && d->v_lamp < 0.25f * vbus &&
                   d->v_lamp < d->v_full) {
            d->v_lamp *= 2.0f;
            restart = true;
        } else if (d->k >= L_FINAL) {
            float         L = 0.0f;
            const uint8_t e = l_solve(m, &L, &d->Rh);
            if (e != MCI_OK) {
                finish(m, e);
                return 0.0f;
            }
            d->res.L    = L;
            d->Lh       = L;
            d->v_cmd    = 0.0f;
            d->progress = 20u;
            levels_begin(m, i);
            break;
        }
        if (restart) {
            d->k    = 0u;
            d->i_lo = 1e9f;
            d->i_hi = -1e9f;
            memset(d->l_i, 0, sizeof d->l_i);
            memset(d->l_v, 0, sizeof d->l_v);
            memset(d->l_n, 0, sizeof d->l_n);
        }
        /* birinci yarım period qısadır (L_HALF/2): cərəyan sıfır ətrafında başlayır */
        d->v_cmd = ((((d->k + L_HALF / 2u) / L_HALF) & 1u) == 0u) ? d->v_lamp : -d->v_lamp;
        break;
    }

    case PH_LEVELS: {
        /* blok = (əvvəlki ms işarəsi, bu ms işarəsi]: həmin aralıqda tətbiq olunmuş gərginlik, cərəyanın
         * trapesiya inteqralı, sayğac fərqi — hamısı eyni aralıqdadır */
        d->b_v += d->v_app;
        d->b_i += 0.5f * (i + d->i_prev);
        d->b_sgn += 0.5f * (sgnf(i) + sgnf(d->i_prev));
        d->b_n++;
        if (tick_ms) {
            block_close(m, i);
            block_reset(m, i);
            if (level_over(m)) {
                level_next(m);
                if (d->state != MCI_RUNNING) {
                    return 0.0f;
                }
                if (d->phase != PH_LEVELS) {
                    break;
                }
            }
        }
        const float lvl    = LEVELS[d->lv];
        const float target = (d->v_emf > 0.0f) ? sgnf(lvl) * fminf(d->v_fric + fabsf(lvl) * d->v_emf, d->v_full)
                                               : lvl * d->v_full;
        const float tr     = (float)RAMP_MS * 1e-3f;
        const float t      = (float)d->blk * d->tb + (float)d->b_n * Ts; /* səviyyənin başlanğıcından, s */
        const float vref   = (t < tr) ? d->v_start + (target - d->v_start) * (t / tr) : target;
        /* cərəyan məhdudlaşdırıcısı: həddə çatanda gərginliyi geri çək, həddən aşağıda yavaş burax */
        if (fabsf(i) > 0.9f * c->i_max) {
            d->limiting = true;
            d->v_back += sgnf(i) * 0.002f * vbus;
        } else if (fabsf(i) < 0.7f * c->i_max) {
            d->limiting = false;
            d->v_back -= sgnf(d->v_back) * fminf(fabsf(d->v_back), 0.0002f * vbus);
        }
        d->v_cmd = vref - d->v_back;
        break;
    }

    case PH_REST:
        d->k++;
        d->v_cmd = ramp_down(d);
        if (d->k >= (RAMP_MS + REST_MS) * d->n_ms) {
            levels_begin(m, i);
        }
        break;

    case PH_STOP:
    default:
        d->k++;
        d->v_cmd = ramp_down(d);
        if (d->k >= (RAMP_MS + STOP_MS) * d->n_ms) {
            solve_step(m); /* finish()-dən sonra mci_isr daha çağırılmır */
            return 0.0f;
        }
        break;
    }

    const float vlim = c->duty_max * vbus;
    const float v    = fmaxf(-vlim, fminf(vlim, d->v_cmd));
    const float duty = (vbus > 1.0f) ? v / vbus : 0.0f;
    d->v_app         = duty * vbus;
    d->i_prev        = i;
    m->duty          = duty;
    m->v_out         = v;
    return duty;
}
