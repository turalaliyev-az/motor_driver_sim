/*
 * mc_ident — fırçalı DC oynağının parametrlərinin node üzərində identifikasiyası (portativ, PC-də test olunur).
 *
 * motor_ctrl-un ayrıca rejimidir (MC_MODE_IDENT): eyni ISR, eyni ölçmələr, eyni qorumalar (i_trip, Vbus,
 * xarici xətalar). Döngülərin heç biri işləmir: körpüyə gərginlik birbaşa verilir. ~1.3 s (ağır yükdə ~3 s).
 * Bütün hesablamalar ISR-dədir (kiçik: 4×4 ən kiçik kvadratlar), yaddaş — mc_t daxilində (~1 KB).
 *
 *   1. Ofset (≥ 50 ms, 0 V):   cərəyan sensorunun qalıq sıfırı. Rotor fırlanırsa (əks-EHQ cərəyanı) pəncərə
 *                              yenidən başlayır; oynaq öz-özünə 0.1·travel gedirsə — MCI_E_MOVED (qravitasiya).
 *   2. L (~0.2 s):             ±V kvadrat dalğa (period 16 ISR), orta moment sıfırdır, rotor durur. Cərəyan
 *                              periodun fazalarına görə ortalanır (sinxron ortalama), sonra ikinci fərq:
 *                                Δ²i_k = (φ−1)·Δi_{k−1} + Σ_j β_j·Δv_{k−j}   (j = 0…2: PWM-in yüklənmə gecikməsi)
 *                              Ofset və əks-EHQ çıxır; ölü vaxt da çıxır (cərəyanın işarəsi dəyişən nümunələr
 *                              atılır). ZOH ilə dəqiq: L = Ts·c / (Σβ·ln(1+c)), c = φ−1. Σβ < 0: sensor tərsdir.
 *                              Amplituda dalğalanma 0.3·i_max-a çatana qədər ikiqat artırılır.
 *   3. Səviyyələr:             +0.4 (sınaq), −0.4, −1.0, +0.4, +1.0, −0.7. Sınaqdan sonra gərginlik planlanır:
 *                              v = ±(R·i_f + Ke·|pay|·ω_max), ω_max — ən sürətli səviyyənin yolu həddin 80%-ni
 *                              keçməsin. Hər səviyyə: 20 ms rampa, sonra pəncərə (4 × 20 ms) sabitləşənə qədər
 *                              (sürət ±4%, cərəyan da sabit, çıxış motorla mütənasib — boşluq keçidi deyil),
 *                              ən çox 600 ms və ya yol həddinə qədər. Səviyyənin ortalamaları pəncərənin son 3
 *                              alt-blokundandır: birincidə keçidin eksponensial quyruğu qalır (o, keçidə aiddir);
 *                              α — orta mövqelərin ikinci fərqi. Cərəyan |i| > 0.9·i_max olanda gərginlik
 *                              geri çəkilir. Yol 1.5·travel-ı keçsə — MCI_E_MOVED (qol düşür).
 *      Elektrik (10 ms bloklar):  v̄ − L·Δi/Δt = R·ī + Ke·ω̄ + Vd·sgn(i)
 *                              blok = eyni aralıqda gərginlik, cərəyanın trapesiya inteqralı, sayğac fərqi.
 *                              10 ms: 1 ms-də encoderin ±1 sayğacı sürəti küyləndirir və R-i sürüşdürür.
 *                              Ke-nin işarəsi motor encoderinin istiqamətini verir; Vd — ölü vaxt + fırça.
 *      Mexanika (növbəli iterasiya):
 *                              pəncərələr:  Kt·ī − J·α = Tc·sgn ω + b·ω + Tg    (α — pəncərədəki təcil)
 *                              keçidlər:    J·(ω_başl − ω_son) = ∫(Kt·i − Tc·sgn ω − b·ω − Tg) dt
 *                              J yalnız eyni istiqamətli keçidlərdən (−0.4→−1.0, +0.4→+1.0): boşluq keçidi və
 *                              ilişmə impulsu təhrif edir. Tg — sabit yük (qravitasiya).
 *      Reduksiya, boşluq (çıxış encoderi varsa, pəncərələrin orta mövqelərindən):
 *                              θm = N·θo + c±  →  N,  boşluq = (c+ − c−)/N  (itirilmiş hərəkət: diş boşluğu +
 *                              sürtünmədən elastik burulma). Qravitasiya sürtünmədən böyükdürsə dişlər bir tərəfdə
 *                              qalır və boşluq görünmür — bu pozada düzgün nəticədir; qravitasiyasız pozada edin.
 *
 * Zaman: blok = motor_ctrl-un mövqe tiki (ts_pos, adətən 1 ms); müddətlər ms-dən bloka çevrilir.
 * Nəticələr konfiqurasiyaya avtomatik yazılmır: master / node_tool onları oxuyur, göstərir və
 * istifadəçi təsdiqləyəndə adi parametrlərlə (R, L, KT, J_LOAD, GEAR, BACKLASH, MOTOR_DIR, OUT_DIR) yazır.
 */
#ifndef MC_IDENT_H
#define MC_IDENT_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MCI_N_LEVELS 6u
#define MCI_SUB      4u  /* sabit pəncərə: 4 × 20 ms                  */
#define MCI_L_PER    16u /* L fazası: kvadrat dalğanın periodu, ISR   */
#define MCI_TRAVEL_DEFAULT 0.2617994f /* rad (15°): mci_config_t.travel = 0 olanda */

typedef enum { MCI_IDLE = 0, MCI_RUNNING = 1, MCI_DONE = 2, MCI_FAILED = 3 } mci_state_t;

typedef enum {
    MCI_OK         = 0,
    MCI_E_ABORT    = 1, /* DISABLE / ESTOP / xəta ilə dayandırıldı                                */
    MCI_E_CURRENT  = 2, /* cərəyan həddində qaldı, motor fırlanmır: tormoz bağlı, mexanika ilişib  */
    MCI_E_NOMOTION = 3, /* motor encoderi hərəkət görmür: encoder kabeli, tormoz                   */
    MCI_E_STEADY   = 4, /* sabit sürətə çatmadı (yol həddi çox kiçik / gərginlik çox böyük)        */
    MCI_E_ISENSE   = 5, /* R < 0: cərəyan sensorunun polaritəsi tərsdir                            */
    MCI_E_FIT      = 6, /* elektrik modeli uyğun gəlmir (qalıq böyük, ölçmələr ziddiyyətli)          */
    MCI_E_L        = 7, /* L ölçülmədi                                                            */
    MCI_E_STATE    = 8, /* başlamaq olmur: oynaq aktivdir və ya xəta var                           */
    MCI_E_MOVED    = 9, /* moment verilmədən oynaq öz-özünə hərəkət etdi: qravitasiya / xarici qüvvə */
} mci_err_t;

typedef struct {
    float v_max;  /* V: test gərginliyi; 0 = avto (0.25·Vbus, ≤ 6 V). Səviyyələr bundan ölçülür.  */
    float travel; /* rad, çıxış valı: başlanğıcdan hər tərəfə icazə verilən yol                   */
} mci_config_t;

typedef struct {
    float   R, L, Kt;    /* Ω, H, Nm/A                                                              */
    float   Vd;          /* V: ölü vaxt + fırça düşküsü                                              */
    float   J;           /* kg·m², motor valına gətirilmiş tam ətalət (J_motor + J_load/N²)          */
    float   Tc, b, Tg;   /* motor valında: Nm, Nm·s/rad, Nm (Tg: sabit yük, işarəli)                 */
    float   gear;        /* çıxış encoderi ilə ölçülmüş reduksiya; 0 = ölçülmədi                    */
    float   backlash;    /* rad, çıxış; < 0 = ölçülmədi                                              */
    int8_t  motor_dir;   /* MOTOR_DIR-in düzgün dəyəri (müsbət gərginlik = müsbət mövqe); 0 = naməlum */
    int8_t  out_dir;     /* OUT_DIR-in düzgün dəyəri; 0 = ölçülmədi                                  */
    float   i_offset;    /* A: 0 V-da qalıq cərəyan (port-un kalibrləməsindən sonra)                 */
    float   fit_rms;     /* V: elektrik modelinin rms qalığı                                         */
    uint8_t n_steady;    /* sabit səviyyələrin sayı (≤ MCI_N_LEVELS)                                 */
} mci_result_t;

/* kiçik ən kiçik kvadratlar toplayıcısı (normal tənliklər, ≤ 4 regressor) */
#define MCI_LS_N 4u
typedef struct {
    float    A[MCI_LS_N][MCI_LS_N];
    float    b[MCI_LS_N];
    float    yy;
    uint32_t n;
} mci_ls_t;

typedef struct {
    bool  steady;
    float w_ss, i_ss;          /* motor valı: rad/s (xam istiqamət), A                    */
    float a_ss;                /* pəncərədəki orta təcil, rad/s² (xam istiqamət)           */
    float th_m, th_o;          /* sabit pəncərədə orta mövqe: motor rad (xam), çıxış rad (xam) */
    float dth_m, dth_o;        /* sabit pəncərədə yol                                     */
    float S_i, S_sgn, S_w, T;  /* keçid hissəsinin inteqralları (sgn/ω — xam istiqamət)    */
} mci_level_t;

typedef struct {
    float S_v, S_i, S_sgn, S_w, S_sgnw; /* 20 ms alt-blokun cəmləri (ms-lik bloklarla)     */
    float S_th_m, S_th_o;
    int32_t c_m0, c_m1, c_o0, c_o1;    /* alt-blokun əvvəli/sonu: sayğaclar               */
    uint32_t n;
} mci_sub_t;

typedef struct {
    mci_config_t cfg;
    mci_result_t res;
    uint8_t      state; /* mci_state_t */
    uint8_t      err;   /* mci_err_t   */
    uint8_t      phase;
    uint8_t      progress; /* % */

    /* ISR vəziyyəti */
    uint32_t k;          /* fazadakı ISR sayı      */
    uint32_t n_ms;       /* 1 ms-dəki ISR sayı     */
    float    tb;         /* blokun müddəti = mövqe tiki (ts_pos), s */
    uint16_t nb_ramp, nb_hold, nb_sub, nb_e; /* müddətlər bloklarla */
    uint32_t k_off;      /* ofset fazasının ümumi ISR sayı (rotor dayanana qədər gözləmə daxil) */
    uint32_t blk;        /* fazadakı 1 ms bloklar  */
    float    v_cmd;      /* V, növbəti ISR üçün    */
    float    v_app;      /* son ISR aralığında tətbiq olunmuş gərginlik */
    float    i_prev;
    float    i_off;
    float    v_full;     /* V: tam səviyyə         */
    float    v_lamp;     /* L fazasının amplitudası */
    float    i_lo, i_hi; /* L: dalğalanma          */
    float    v_start;    /* rampanın başlanğıcı    */
    float    v_back;     /* cərəyan məhdudlaşdırıcısının geri çəkdiyi gərginlik */
    float    last_ap;    /* son |yol|, rad         */
    float    Lh;         /* L-in təxmini (H)       */
    float    Rh;         /* R-in təxmini (L fazasından), Ω */
    float    v_fric;     /* V: səviyyə = ±(v_fric + |pay|·v_emf); v_emf = 0 → ±pay·v_full */
    float    v_emf;
    uint8_t  lv;         /* cari səviyyə           */
    uint8_t  retries;
    uint8_t  sv_stage;   /* hesablamanın mərhələsi (hər ISR tikində biri) */
    float    sv_J;       /* mexanika iterasiyasının J-si */
    bool     limiting;   /* cərəyan həddi         */
    uint32_t lim_ms;     /* həddə olub tərpənməyən ms */
    int32_t  c_m_start, c_o_start; /* fazanın əvvəlində sayğaclar (xam) */
    bool     o_ok;       /* bütün səviyyələrdə çıxış encoderi etibarlı idi */

    /* 1 ms blok */
    float    b_v, b_i, b_sgn;
    float    b_i0;       /* blokun əvvəlindəki cərəyan */
    uint32_t b_n;
    int32_t  b_cm0;      /* blokun əvvəlindəki motor sayğacı (xam) */

    /* elektrik reqressiyasının bloku (bir neçə ms: encoderin kvantlanması azalır) */
    float    e_v, e_i, e_s, e_T, e_i0;
    int32_t  e_cm0;
    uint8_t  e_n;

    /* səviyyə: alt-bloklar (halqa) və keçid inteqralları */
    mci_sub_t sub[MCI_SUB + 1u]; /* halqa: MCI_SUB tam + 1 açıq */
    uint8_t   sub_w;     /* yazılan (açıq) alt-blok */
    uint8_t   sub_cnt;   /* tamamlanmış alt-bloklar */
    float     lv_S_i, lv_S_sgn, lv_S_w, lv_T;
    int32_t   lv_cm0;
    mci_level_t lev[MCI_N_LEVELS];

    float     l_i[MCI_L_PER], l_v[MCI_L_PER]; /* L: periodun fazalarına görə cəmlər (sinxron ortalama) */
    uint16_t  l_n[MCI_L_PER];
    mci_ls_t  ls_e;
    float     e_ss;      /* elektrik qalığı üçün */
} mci_t;

#ifdef __cplusplus
}
#endif

#endif /* MC_IDENT_H */
