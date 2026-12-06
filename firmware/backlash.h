/*
 * backlash — reduktor boşluğunun kompensasiyası (öyrənən). Portativ C, float.
 *
 * Problem: motor istiqamətini dəyişəndə dişlilər boşluğun (b) o biri tərəfinə keçməlidir. Bu müddətdə
 * motor fırlanır, çıxış valı isə yerində durur. İkili döngüdə (motor + çıxış encoderi) bu fərqi yavaş
 * düzəliş inteqratoru (corr, ~2 Hz) yığmalıdır. Nəticədə hər dönüşdən sonra ~0.25 s ərzində b qədər
 * izləmə xətası yaranır. Kartezian hərəkətdə alət ucunu yoldan millimetrlərlə çıxaran da budur.
 *
 * Həll: motor tərəfinin hədəfinə hərəkət istiqamətindən asılı ofset əlavə olunur:
 *     motor hədəfi = sp + corr + off,   off → dir·b̂/2
 * Dönüş anında off bir tərəfdən o birinə eksponensial yaxınlaşma ilə keçir (zaman sabiti tau, sürət ≤ slew):
 * əvvəl sürətli, kontakta yaxın yavaş. Sabit sürətlə keçəndə motor tərəfi (gətirilmiş ətalət J_m·N², yükdən
 * çox ağır) yükə zərbə ilə dəyir və yük boşluğun yarısı qədər irəli sıçrayır. off-un sürəti (off_vel)
 * sürət döngüsünə feedforward kimi verilir.
 *
 * Öyrənmə (yalnız çıxış encoderi olanda): oturmuş halda motor tərəfinin ümumi ofseti m = corr + off
 * d istiqamətində c₀ + d·b/2-dir (b̂-dən asılı deyil). Ona görə iki ardıcıl dönüşdəki m-lərin fərqi
 * boşluğun özüdür: b_ölçülən = d·(m_indi − m_əvvəlki). Hər dönüşdə b̂ += g·(b_ölçülən − b̂).
 * Qravitasiya kimi daimi yük dişliləri bir tərəfdə saxlayırsa, effektiv boşluq 0-dır və b̂ 0-a gedir.
 * m dönüş anında yox, hərəkət zamanı ölçülür (dönüşdən t_min sonra, setpoint ən azı v_learn sürətlə
 * gedəndə): uzun dayanmada yük sürtünmə ilə ilişib qalır və motorun boşluqdakı yeri təyin olunmur.
 *
 * İstiqamət setpoint-in mövqeyindən histerezislə təyin olunur: cari istiqamətdəki ekstremumdan hyst qədər
 * geri qayıdanda dönüş sayılır. Sürətin işarəsi yaramır: STREAM mövqeləri 0.01° addımla gəlir və
 * interpolyasiya olunmuş sürət hər addım sərhədində ±5°/s sıçrayır (dayanmada da).
 *
 * Yük nəzərə alınmaqla (bl_set_load, DC node-lar: motor cərəyanı ölçülür): dişlilərin hansı tərəfdə
 * kontaktda olduğunu hərəkət istiqaməti yox, ötürülən momentin işarəsi təyin edir. d istiqamətində bərabər
 * hərəkətdə orta cərəyan ī = g + d·f-dir (g — daimi yük: qravitasiya; f — sürtünmə; ətalət payı J·ā/(Kt·N)
 * setpoint-in sürətindən hesablanıb çıxılır). Dönüşdə
 *     g = ī − d_köhnə·f̂;   |g| > hədd  ->  kontakt sign(g) tərəfində qalır ("saxla"), ofset dəyişmir
 * (qravitasiya dişliləri bir tərəfdə saxlayır: off-u çevirmək yükü b qədər itələyərdi). Əks halda çevirmə.
 * f̂ ardıcıl iki intervaldan öyrənilir: f = d·(ī − ī_əvvəlki)/2. b̂ yalnız kontakt tərəfi həqiqətən dəyişən
 * dönüşlərdə öyrənilir (qravitasiya altında b̂ 0-a getmir).
 *
 * "Saxla" həddi. Cərəyandan öyrənilən f̂ motorun öz sürtünməsini də ehtiva edir (dişlidən keçmir), ona görə
 * fiziki şərt (|g| > yük tərəfinin sürtünməsi) cərəyandan dəqiq qurulmur. Başlanğıc hədd ehtiyatlıdır:
 * 1.5·f̂ + keep_margin. Daha aşağı hədd çıxış encoderinin sübutu ilə öyrənilir (keep_thr = 0.8·|g|):
 *   - yoxlama çevirməni geri alıb və g yükün o tərəfə sıxdığını göstərir (aşağıda, hal (a));
 *   - m göstərir ki, çevirmədən sonra dişlilər tərəf dəyişməyib (səhv çevirmə: ağır yük yoxlamaya gec çatır);
 *   - dayanmadakı cərəyan sürtünmə zolağından xeyli böyükdür (> 2.5·f̂): ilk hərəkətdən əvvəl.
 * m saxlamanın səhv olduğunu göstərsə (dişlilər keçib), öyrənilmiş hədd silinir. f̂ hələ yığılmayıbsa g-nin
 * xətası ~f̂-dir, hədd ondan aşağı olmur.
 *
 * Qeydin düzəldilməsi (relabel): m = corr + off fiziki kəmiyyətdir; qərar səhv çıxanda (səhv saxlama/çevirmə)
 * side və off həqiqi kontakta uyğunlaşdırılır, corr isə elə dəyişdirilir ki, motorun hədəfi dəyişməsin.
 * Əks halda corr gizli b daşıyar və sonrakı bütün qərarlar tərs olar.
 *
 * İlk hərəkət: dayanmadakı cərəyan sürtünmə zolağından (1.5·f̂) böyükdürsə dişlilərin söykəndiyi tərəfi göstərir:
 * istinad (corr ↔ off) ona görə köçürülür, motorun hədəfi dəyişmir.
 *
 * Yoxlama (probe, çıxış encoderi olanda): düzgün çevirmədə yük boşluq keçilənə qədər yerində durur, yəni
 * setpoint-dən yalnız geri qala bilər. Dönüşdən sonrakı t_probe ərzində yük hərəkət istiqamətində setpoint-i
 * (dönüş anındakı fərqə nisbətən) probe_thr qədər QABAQLAYIRSA, yük motorla birlikdə gedir. İki səbəb var,
 * daimi yükün işarəsi ayırd edir:
 *   (a) sign(g) = −d: yük motoru −d tərəfdən sıxır, motor geri çəkildikcə yük onun ardınca düşür: kontakt −d
 *       tərəfində qalıb -> side = −d, hədd öyrədilir;
 *   (b) sign(g) = d (və ya ilk hərəkətdə yük yoxdur): motor yükü itələyir, kontakt artıq d tərəfindədir və
 *       qeyd tərsdir -> side = d, istinad dönüş anındakı vəziyyətə köçürülür.
 * Çevirmədə boşluğun ilk hissəsi yavaş (slew_probe) keçilir ki, səhv çevirmədə yük atılmasın: qiyməti b
 * əvəzinə ~probe_thr olur. Bu hissə adətən 25%-dir; daimi yük ölçüləndirsə (|g| > hədd/4: ağır yük yavaş düşür) 50%.
 * Çevirmələri ardıcıl iki dəfə təsdiqlənmiş və yükü kiçik oynaq (məs. baza) sürətli çevirir.
 *
 * Açıq döngüdə (çıxış encoderi yoxdur) b̂ = konfiqurasiyadakı b, öyrənmə yoxdur.
 */
#ifndef BACKLASH_H
#define BACKLASH_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* parametrlər */
    float b0;    /* rad, başlanğıc təxmin (0 = kompensasiya yoxdur)          */
    float b_max; /* rad, öyrənilən b̂-nin yuxarı həddi                       */
    float slew;  /* rad/s, off-un maksimum keçid sürəti (çıxış valı üzrə)    */
    float tau;   /* s, off-un məqsədə eksponensial yaxınlaşma sabiti          */
    float hyst;  /* rad, dönüş üçün ekstremumdan geri qayıtma həddi          */
    float gain;  /* 0..1, öyrənmə əmsalı (0 = öyrənmə yoxdur)                */
    float t_min;   /* s, dönüşdən sonra m ölçülməzdən əvvəl gözləmə          */
    float v_learn; /* rad/s, m yalnız setpoint bu sürətdən sürətli gedəndə   */
    bool  use_load; /* yük göstəricisi (motor cərəyanı) verilir: bl_set_load()  */
    float ld_tau;   /* s, dayanmadakı yük filtrinin zaman sabiti                 */
    float fric0;    /* yük vahidi (A): sürtünmənin başlanğıc təxmini f̂          */
    float fric_max; /* f̂-nin yuxarı həddi                                       */
    float margin;   /* yük vahidi: ölçmənin səs-küy həddi                         */
    float keep_margin; /* yük vahidi: "daimi yük sürtünmədən böyükdür" qərarının ehtiyatı */
    float k_acc;    /* yük vahidi / (rad/s²): ətalət payı (DC: (J_yük + J_m·N²)/(Kt·N), A·s²/rad) */
    float probe_thr; /* rad, yoxlamanın həddi (0 = yoxlama yoxdur)               */
    float t_probe;   /* s, dönüşdən sonra yoxlama pəncərəsi                      */
    float slew_probe; /* rad/s, yoxlanan çevirmədə boşluğun ilk 25%-inin keçid sürəti */

    /* vəziyyət */
    float    b_est;    /* rad, cari təxmin b̂                         */
    int8_t   dir;      /* −1, 0 (hələ hərəkət olmayıb), +1            */
    float    ext;      /* rad, cari istiqamətdəki ekstremum (dir = 0: başlanğıc) */
    bool     ext_ok;
    int8_t   side;     /* −1/+1: hazırkı intervalda kontaktın gözlənilən tərəfi (off → side·b̂/2) */
    int8_t   act_prev; /* əvvəlki intervalın ölçülmüş kontakt tərəfi (0 = məlum deyil)      */
    float    off;      /* rad, tətbiq olunan ofset                     */
    float    off_start; /* rad, off dönüş anında (yavaş başlanğıc üçün)  */
    float    off_vel;  /* rad/s, off-un bu addımdakı sürəti            */
    float    m_move;   /* cari intervalda, hərəkətdə corr + off          */
    float    m_prev;   /* əvvəlki intervalın m-i                         */
    bool     have_move, have_prev;
    float    sp_last;
    float    t_since;  /* s, son dönüşdən bəri                         */
    float    ld_f;     /* filtrlənmiş yük (dayanmada daimi yük)          */
    float    ld_sum;   /* cari intervalda, bərabər hərəkətdə yük cəmi     */
    uint32_t ld_n;
    float    ld_t;     /* s, yük pəncərəsinin uzunluğu                    */
    float    vf, vf0, vf_last; /* rad/s, filtrlənmiş setpoint sürəti; pəncərənin əvvəli və sonu */
    float    ld_prev;  /* əvvəlki intervalın orta yükü                     */
    bool     have_ld_prev;
    float    fric;     /* f̂                                             */
    uint32_t n_rev;    /* dönüş sayı (diaqnostika)                     */
    uint32_t n_learn;  /* öyrənmə addımı sayı                          */
    bool     probed;   /* bu dönüşdə yoxlama artıq qərar verib          */
    bool     gentle;   /* bu çevirmədə yavaş başlanğıc (daimi yük ola bilər) */
    float    gentle_frac; /* boşluğun yavaş keçilən hissəsi (0.25; daimi yük həddə yaxındırsa 0.5) */
    uint32_t n_keep;   /* yük səbəbindən çevrilməyən dönüşlər           */
    uint32_t n_abort;  /* çıxış encoderinin düzəltdiyi qərarlar          */
    float    keep_thr; /* yük vahidi: çıxış encoderindən öyrənilən "saxla" həddi (0 = hələ yoxdur) */
    float    g_dec;    /* son dönüşdəki daimi yük təxmini (qərarın əsası)  */
    bool     g_dec_ok;
    uint32_t n_wrong_keep; /* m-in aşkar etdiyi səhv saxlamalar         */
    uint32_t n_wrong_flip; /* m-in aşkar etdiyi səhv çevirmələr (yoxlama tutmayıb) */
    uint32_t n_ok;     /* ardıcıl təsdiqlənmiş çevirmələr (sərbəst oynaq) */
    bool     start_flip; /* cari interval dayanmadan ilk hərəkətdir      */
    uint32_t n_fric;   /* f̂-nin yenilənmə sayı                          */
    float    oe0;      /* rad, dönüş anında pos_out − sp_pos (yoxlama üçün) */
} bl_t;

/* b0 = 0 kompensasiyanı söndürür. Qalan parametrlər üçün məqbul defaultlar qoyulur. */
void bl_init(bl_t *b, float b0, float gain);
/* Yük nəzərə alınsın: bl_step-in load arqumenti işarəli yük göstəricisidir (DC: motor cərəyanı, A;
 * müsbət = çıxış valını + istiqamətə itələyir). fric0: sürtünmənin başlanğıc təxmini, margin: səs-küy həddi,
 * keep_margin: "saxla" qərarının ehtiyatı, k_acc: setpoint-in sürətlənməsinin yükə payı (ətalət). */
void bl_set_load(bl_t *b, float fric0, float margin, float keep_margin, float k_acc);
/* Ofseti sıfırla (enable zamanı); öyrənilən b̂ və f̂ saxlanılır. */
void bl_reset(bl_t *b);
/* Hər mövqe addımında (ts) bir dəfə. corr: ikili döngünün düzəlişi (öyrənmə üçün; NULL = açıq döngü,
 * öyrənmə yoxdur; ilk hərəkətdə istinad köçürülə bilər). out_err: pos_out − sp_pos (NULL = çıxış encoderi
 * yoxdur, yoxlama da yoxdur). load: bl_set_load() çağırılıbsa istifadə olunur.
 * Qaytarır: off (motor tərəfinin hədəfinə əlavə olunur). */
float bl_step(bl_t *b, float sp_pos, float *corr, const float *out_err, float load, float ts);

#ifdef __cplusplus
}
#endif

#endif /* BACKLASH_H */
