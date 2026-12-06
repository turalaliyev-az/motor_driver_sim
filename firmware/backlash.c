#include "backlash.h"

#include <math.h>
#include <string.h>

#define BL_DEG     0.017453292519943295f
#define BL_LD_NMIN 20u /* intervalın orta yükü üçün minimum nümunə (20 ms) */

void bl_init(bl_t *b, float b0, float gain)
{
    memset(b, 0, sizeof *b);
    b->b0    = b0 > 0.0f ? b0 : 0.0f;
    b->b_max = 3.0f * b->b0;
    b->slew  = 60.0f * BL_DEG;
    b->tau   = 0.012f; /* 1° boşluğun 95%-i ~40 ms-də keçilir, kontakta yumşaq */
    b->hyst  = 0.03f * BL_DEG; /* stream-in 0.01°-lik kvantı dönüş sayılmasın */
    b->gain  = gain;
    b->t_min   = 0.15f;
    b->v_learn = 0.5f * BL_DEG;
    b->ld_tau  = 0.05f;
    b->probe_thr = 0.1f * b->b0;
    b->t_probe   = 0.4f;
    b->slew_probe = 10.0f * BL_DEG;
    b->b_est = b->b0;
}

void bl_set_load(bl_t *b, float fric0, float margin, float keep_margin, float k_acc)
{
    b->use_load = true;
    b->k_acc    = k_acc;
    b->keep_margin = keep_margin > 0.0f ? keep_margin : 0.0f;
    b->fric0    = fric0 > 0.0f ? fric0 : 0.0f;
    b->fric_max = 3.0f * b->fric0;
    b->margin   = margin > 0.0f ? margin : 0.0f;
    b->fric     = b->fric0;
}

void bl_reset(bl_t *b)
{
    b->dir          = 0;
    b->side         = 0;
    b->act_prev     = 0;
    b->off          = 0.0f;
    b->off_vel      = 0.0f;
    b->have_move    = false;
    b->have_prev    = false;
    b->t_since      = 0.0f;
    b->ext_ok       = false;
    b->ld_sum       = 0.0f;
    b->ld_n         = 0u;
    b->have_ld_prev = false;
    b->probed       = true;
    b->g_dec_ok     = false; /* öyrənilən keep_thr saxlanılır */
}

static int8_t sgn8(float v)
{
    return (int8_t)((v > 0.0f) - (v < 0.0f));
}

/* Daimi yük g sürtünmədən böyükdürsə, kontakt hərəkət istiqamətindən asılı olmayaraq sign(g) tərəfindədir.
 * f̂ cərəyandan öyrənilir və motorun öz sürtünməsini də ehtiva edir; hədd 1.5·f̂ + keep_margin ehtiyatlıdır:
 * yalnız əmin olanda saxlayır. Arada qalan hallarda adi çevirmə edilir, onu çıxış encoderi yoxlayır (probe)
 * və səhv çevirmənin qiyməti kiçikdir. */
static float keep_threshold(const bl_t *b)
{
    const float thr0 = 1.5f * b->fric + b->keep_margin;
    if (b->keep_thr <= 0.0f) {
        return thr0;
    }
    /* çıxış encoderinin təsdiqlədiyi hədd: səs-küy həddindən aşağı düşmür, ehtiyatlı həddən yuxarı qalxmır.
     * f̂ hələ yığılmayıbsa g = ī − d·f̂-nin xətası f-in xətası qədərdir (yenilənməmiş: ~f̂, bir yenilənmədən
     * sonra: ~f̂/2), işarəsi dəyişə bilər: hədd bu qeyri-müəyyənlikdən aşağı olmur */
    float lo = fmaxf(b->keep_thr, b->margin);
    if (b->n_fric < 2u) {
        lo = fmaxf(lo, (b->n_fric == 0u ? 1.0f : 0.5f) * b->fric + b->margin);
    }
    return fminf(lo, thr0);
}

static int8_t side_for(const bl_t *b, float g, int8_t dir)
{
    return (fabsf(g) > keep_threshold(b)) ? sgn8(g) : dir;
}

/* Kontaktın qeydini düzəlt: off = s·b̂/2 olsun, motorun hədəfi (corr + off) dəyişmir. */
static void relabel(bl_t *b, float *corr, int8_t s)
{
    const float o = (float)s * 0.5f * b->b_est;
    if (corr != NULL) {
        *corr += b->off - o;
    }
    b->off = o;
}

/* Dönüşdə: bitən intervalın ölçmələri ilə öyrən və yeni intervalın kontakt tərəfini seç. */
static int8_t on_reversal(bl_t *b, float *corr, int8_t nd)
{
    b->n_rev++;
    const bool have_ld = b->use_load && b->ld_n >= BL_LD_NMIN && b->ld_t > 0.0f;
    /* orta yükdən intervalın orta sürətlənməsinin payını çıxar: ī − k_acc·(v_son − v_baş)/T */
    const float ld = have_ld ? b->ld_sum / (float)b->ld_n - b->k_acc * (b->vf_last - b->vf0) / b->ld_t : 0.0f;

    /* Bitən intervalın kontakt tərəfi: qeyd (side) m ilə yoxlanır. m = corr + off fiziki kəmiyyətdir
     * (kontakt s tərəfində olanda c₀ + s·b/2), əvvəlki intervala nisbətən dəyişməsi dişlilərin tərəf dəyişib-
     * dəyişmədiyini göstərir: dm = act_prev·Δm ≈ −b (dəyişib) və ya ≈ 0 (dəyişməyib). Qeyd səhvdirsə düzəldilir
     * (relabel), əks halda corr gizli b daşıyar və sonrakı qərarlar tərs olar. */
    int8_t      act   = b->side;
    const float b_ref = fmaxf(b->b_est, 0.5f * b->b0);
    const bool  mok   = b->have_move && b->have_prev && b->act_prev != 0;
    const float dm    = mok ? (float)b->act_prev * (b->m_move - b->m_prev) : 0.0f;
    if (mok && act == b->act_prev && dm < -0.5f * b_ref) {
        /* səhv saxlama: dişlilər o biri tərəfə keçib (daimi yük sürtünməni üstələmirdi). Öyrənilmiş hədd silinir,
         * ehtiyatlı hədd (1.5·f̂ + keep_margin) qayıdır: səhv saxlamanın qiyməti b-dir, səhv çevirmənin isə
         * (yavaş başlanğıc + yoxlama) ~probe_thr */
        b->keep_thr = 0.0f;
        b->n_wrong_keep++;
        act = (int8_t)-b->act_prev;
        relabel(b, corr, act);
    } else if (mok && act != b->act_prev && dm > -0.5f * b_ref && b->g_dec_ok && fabsf(b->g_dec) > b->margin &&
               sgn8(b->g_dec) == b->act_prev) {
        /* səhv çevirmə: dişlilər daimi yükün tərəfində qalıb, yoxlama tutmayıb (ağır yük motorun ardınca yavaş
         * gəlir). Bu yük "saxla" üçün kifayətdir: hədd onun altına endirilir; b̂ bu ölçmə ilə öyrənilmir */
        const float t = 0.8f * fabsf(b->g_dec);
        b->keep_thr   = (b->keep_thr > 0.0f) ? fminf(b->keep_thr, t) : t;
        b->n_wrong_flip++;
        b->n_ok = 0u;
        act     = b->act_prev;
        relabel(b, corr, act);
    }
    /* sürtünmə: ī_d = g + d·f, ī_{−d} = g − d·f  ->  f = d·(ī_d − ī_{−d})/2 (g iki intervalda təxminən eyni) */
    if (have_ld && b->have_ld_prev) {
        float fm = 0.5f * (float)b->dir * (ld - b->ld_prev);
        fm       = fminf(fmaxf(fm, 0.0f), b->fric_max);
        b->fric += 0.5f * (fm - b->fric);
        b->n_fric++;
    }
    /* b̂: m = corr + off kontakt s tərəfində olanda c₀ + s·b/2-dir. Yalnız tərəf dəyişibsə məlumat verir. */
    if (b->gain > 0.0f && mok && act != b->act_prev) {
        const float meas = (float)act * (b->m_move - b->m_prev);
        /* çevirmə təsdiqləndi: dişlilər həqiqətən o biri tərəfə keçib */
        b->n_ok = (meas > 0.5f * b_ref) ? b->n_ok + 1u : 0u;
        b->b_est += b->gain * (meas - b->b_est);
        b->b_est = fminf(fmaxf(b->b_est, 0.0f), b->b_max);
        b->n_learn++;
    }
    b->m_prev       = b->m_move;
    b->have_prev    = b->have_move;
    b->have_move    = false;
    b->act_prev     = act;
    b->ld_prev      = ld;
    b->have_ld_prev = have_ld;

    /* Yavaş başlanğıc: f̂ motorun öz sürtünməsini də ehtiva edir, ona görə "yük sürtünmədən kiçikdir, çevirmə
     * şübhəsizdir" qərarını yalnız cərəyandan vermək olmur (bilək: yük 0.1 A, f̂ 0.17 A, dişlilər isə yükün
     * tərəfində qalır). Çevirmələri ardıcıl iki dəfə təsdiqlənmiş (n_ok) və yükü kiçik olan oynaq sürətli
     * çevirir; qalanları boşluğun ilk 25%-ini yavaş keçir (~25 ms gec). */
    b->gentle      = true;
    b->gentle_frac = 0.25f;
    b->g_dec_ok    = false;
    if (!have_ld) {
        return nd; /* yük məlum deyil: adi çevirmə (yavaş başlanğıcla) */
    }
    const float  g = ld - (float)b->dir * b->fric;
    const int8_t s = side_for(b, g, nd);
    b->g_dec    = g;
    b->g_dec_ok = true;
    b->gentle   = !(b->n_ok >= 2u && fabsf(g) < 0.5f * keep_threshold(b));
    /* daimi yük ölçüləndirsə (ağır, qravitasiyalı oynaq): yük motorun ardınca yavaş "düşür"
     * (3.5 Nm / 1.2 kg·m²: 0.1° ~35 ms-də), yavaş hissə və yoxlama pəncərəsi uzadılır */
    b->gentle_frac = (fabsf(g) > 0.25f * keep_threshold(b)) ? 0.5f : 0.25f;
    if (s != nd) {
        b->n_keep++;
    }
    return s;
}

/* Dayanmadan ilk hərəkət: dayanmadakı yük dişlilərin söykəndiyi tərəfi göstərir. enable-da motorun istinadı
 * çıxış valına bərabər götürülür (off = 0), yəni o tərəf artıq "sıfırdır": istinadı köçür ki, off = s₀·b̂/2
 * olsun, motorun hədəfi (corr + off) isə dəyişməsin. */
static int8_t on_start(bl_t *b, float *corr, int8_t nd)
{
    b->gentle = true; /* dişlilərin yeri məlum deyil */
    b->g_dec    = b->ld_f; /* dayanmada daimi yük = cərəyan (yoxlama üçün) */
    b->g_dec_ok = b->use_load;
    b->gentle_frac = (b->use_load && fabsf(b->ld_f) > 0.25f * keep_threshold(b)) ? 0.5f : 0.25f;
    /* dayanmada cərəyan ilişmə zolağının (±f) istənilən yerində ola bilər: yalnız ondan böyükdürsə daimi yükdür */
    if (!b->use_load || corr == NULL || fabsf(b->ld_f) <= fminf(keep_threshold(b), 1.5f * b->fric + 2.0f * b->margin)) {
        return nd;
    }
    const int8_t s0 = sgn8(b->ld_f);
    const float  o  = (float)s0 * 0.5f * b->b_est;
    /* dayanmadakı cərəyan = daimi yük ± ilişmə (≲ 1.3·f̂). Sürtünmə zolağından xeyli böyükdürsə (> 2.5·f̂),
     * yük hərəkətdə də dişliləri öz tərəfində saxlayır: "saxla" həddi buradan başladılır (səhvdirsə, səhv saxlama
     * yoxlaması onu silir). Əks halda ilk çevirmədə yoxlama öyrədir, ağır yükdə qiyməti ~0.2° olur */
    if (b->keep_thr <= 0.0f && fabsf(b->ld_f) > 2.5f * b->fric + 2.0f * b->margin) {
        b->keep_thr = 0.8f * fabsf(b->ld_f);
    }
    *corr -= o - b->off;
    b->off = o;
    if (s0 != nd) {
        b->n_keep++;
    }
    return s0;
}

/* Dönüşdən sonra çevirməni çıxış encoderi ilə yoxla (bir dəfə). Düzgün keçiddə yük boşluq keçilənə qədər
 * yerində durur, yəni yeni istiqamətdə setpoint-dən yalnız geri qala bilər. Çevirmə seçilib, yük isə yeni
 * istiqamətdə setpoint-i probe_thr qədər QABAQLAYIRSA, dişlilər kontaktda idi (qravitasiya və ya digər daimi yük
 * onları köhnə tərəfdə saxlayır, motor isə yükü itələyir): çevirmə geri alınır.
 * Tərsi (saxlama seçilib, yük geri qalır) yoxlanmır: ağır yük cərəyan həddində də geri qalır, səbəbi ayırd
 * edilmir və səhv "gec çevirmə" yükü atar. */
static void probe(bl_t *b, float *corr, float out_err)
{
    if (b->probed || b->t_since > b->t_probe || b->dir == 0 || b->side != b->dir) {
        return;
    }
    /* yalnız yavaş başlanğıcda (boşluğun ilk 30%-i): b̂ həqiqi boşluqdan 3 dəfə böyük olsa da motor hələ o biri
     * dişə çatmayıb, yük qabağa gedirsə səbəb yalnız kontakt ola bilər. Sonra zərbə ağır yükü də qabağa atar. */
    if ((float)b->dir * (b->off - b->off_start) > (b->gentle_frac + 0.05f) * b->b_est) {
        b->probed = true;
        return;
    }
    /* dönüş anındakı fərqə nisbətən: əvvəlki istiqamətdəki izləmə gecikməsi yeni istiqamətdə "qabaqlama" kimi
     * görünür, bu kontakt deyil. Kontaktda yük motorla birlikdə gedir: setpoint-ə nisbətən off qədər irəliləyir */
    if ((float)b->dir * (out_err - b->oe0) > b->probe_thr) {
        b->probed = true;
        b->n_abort++;
        b->n_ok = 0u;
        /* Yük motorla birlikdə gedir. İki səbəb ola bilər, daimi yükün işarəsi ayırd edir:
         *  (a) sign(g) = −dir: yük motoru −dir tərəfdən sıxır (qravitasiya), motor geri çəkildikcə yük onun ardınca
         *      "düşür": kontakt −dir tərəfində qalıb, çevirmə səhvdir -> side = −dir, "saxla" həddi öyrədilir;
         *  (b) sign(g) = dir (və ya ilk hərəkətdə yük yoxdur): motor yükü itələyir, yəni kontakt artıq dir
         *      tərəfindədir və side-in qeydi tərsdir -> side = dir, istinad dönüş anındakı vəziyyətə köçürülür. */
        const bool   gk = b->g_dec_ok && fabsf(b->g_dec) > b->margin;
        const int8_t sg = sgn8(b->g_dec);
        int8_t       s  = (int8_t)-b->dir;
        if (gk && sg == -b->dir) {
            const float t = 0.8f * fabsf(b->g_dec);
            b->keep_thr   = (b->keep_thr > 0.0f) ? fminf(b->keep_thr, t) : t;
        } else if ((gk && sg == b->dir) || (b->start_flip && !gk)) {
            s = b->dir;
            b->have_prev = false; /* qeyd tərs idi: bu intervalın m-i ilə b̂ öyrənilmir */
        }
        b->side = s;
        if (corr != NULL && (s == b->dir || b->start_flip)) {
            /* istinadı köçür: off = side·b̂/2 kontakta (dönüş anındakı vəziyyətə) uyğun olsun; motorun hədəfi bu an
             * dəyişmir, off isə o vəziyyətə qayıdır (ilk hərəkətdə off_start boşluğun ortası yox, kontaktın özüdür) */
            const float o = (float)s * 0.5f * b->b_est;
            *corr += b->off_start - o;
            b->off       = o + (b->off - b->off_start);
            b->off_start = o;
        }
    }
}

float bl_step(bl_t *b, float sp_pos, float *corr, const float *out_err, float load, float ts)
{
    b->off_vel = 0.0f;
    if (b->b0 <= 0.0f) {
        return 0.0f;
    }
    b->t_since += ts;
    if (b->use_load) {
        b->ld_f += (load - b->ld_f) * fminf(1.0f, ts / b->ld_tau);
    }

    if (!b->ext_ok) {
        b->ext     = sp_pos;
        b->sp_last = sp_pos;
        b->ext_ok  = true;
    }
    /* hərəkətdə, oturmuş halda m-i və yükü yadda saxla (öyrənmə üçün) */
    const bool moving = fabsf(sp_pos - b->sp_last) > b->v_learn * ts;
    b->vf += ((sp_pos - b->sp_last) / ts - b->vf) * fminf(1.0f, ts / 0.02f); /* setpoint sürəti, 20 ms filtr */
    b->sp_last        = sp_pos;
    if (b->dir != 0 && moving && b->t_since >= b->t_min) {
        if (corr != NULL) {
            b->m_move    = *corr + b->off;
            b->have_move = true;
        }
        if (b->use_load) {
            if (b->ld_n == 0u) {
                b->vf0  = b->vf;
                b->ld_t = 0.0f;
            } else {
                b->ld_t += ts;
            }
            b->ld_sum += load;
            b->ld_n++;
            b->vf_last = b->vf;
        }
    }
    int8_t nd = b->dir;
    if (b->dir > 0) {
        b->ext = fmaxf(b->ext, sp_pos);
    } else if (b->dir < 0) {
        b->ext = fminf(b->ext, sp_pos);
    }
    if (sp_pos > b->ext + b->hyst && b->dir <= 0) {
        nd = 1;
    } else if (sp_pos < b->ext - b->hyst && b->dir >= 0) {
        nd = -1;
    }
    if (nd != b->dir) {
        b->start_flip = (b->dir == 0);
        b->oe0        = (out_err != NULL) ? *out_err : 0.0f;
        b->side    = (b->dir != 0) ? on_reversal(b, corr, nd) : on_start(b, corr, nd);
        b->dir     = nd;
        b->ext     = sp_pos;
        b->t_since = 0.0f;
        b->ld_sum  = 0.0f;
        b->ld_n    = 0u;
        b->off_start = b->off;
        /* yoxlama yalnız həqiqi keçiddə: çevirmə seçilib və off boşluğun yarısından çox dəyişməlidir */
        b->probed = (out_err == NULL) || b->probe_thr <= 0.0f || b->side != b->dir ||
                    (float)b->dir * ((float)b->side * 0.5f * b->b_est - b->off) < 0.5f * b->b_est;
    }
    if (out_err != NULL) {
        probe(b, corr, *out_err);
    }

    /* off məqsədə eksponensial yaxınlaşır, sürət ≤ slew. Yoxlanan çevirmədə boşluğun ilk 25%-i yavaş keçilir:
     * dişlilər kontaktdadırsa, yük bu sürətlə itələnir və yoxlama onu atmadan dayandırır. */
    const float goal = (float)b->side * 0.5f * b->b_est;
    float       slew = b->slew;
    if (b->gentle && !b->probed && b->dir != 0 && b->side == b->dir &&
        (float)b->dir * (b->off - b->off_start) < b->gentle_frac * b->b_est) {
        slew = fminf(slew, b->slew_probe);
    }
    const float step = slew * ts;
    const float d    = (goal - b->off) * fminf(1.0f, ts / b->tau);
    const float mv   = (d > step) ? step : ((d < -step) ? -step : d);
    b->off += mv;
    b->off_vel = mv / ts;
    return b->off;
}
