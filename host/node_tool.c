/*
 * node_tool — node-ların CAN üzərindən quraşdırılması və diaqnostikası (bring-up / servis aləti).
 *
 *   node_tool [-i udp|vcan0|can0] [-r] KOMANDA ...
 *
 *     scan                         bus-dakı node-ları tap (REQ_INFO hər ID-yə + 1 Hz INFO-ları dinlə)
 *     info    N                    tam diaqnostika: versiya, reset səbəbi, sistem bayraqları, Vbus, temperatur,
 *                                  ISR yükü, CAN xətaları, stek ehtiyatı, xəta bitləri — izahları ilə
 *     dump    N                    bütün parametrlər (* = SAVE ilə flash-a yazılır)
 *     get     N PAR [PAR ...]      PAR: ad (i_max, gear, ...) və ya nömrə (0x12)
 *     set     N PAR DƏYƏR [...]    dəyər mühəndis vahidində (A, °, V, Hz, Ω ...); -r ilə xam tam ədəd.
 *                                  out_zero here = "indiki mövqe 0°-dir"
 *     save    N                    parametrləri flash-a yaz
 *     reboot  N                    proqram reset, node-un yenidən qalxmasını gözlə
 *     reset-params N               flash-dakı parametrləri sil (növbəti açılışda default)
 *     set-id  N YENİ               NODE_ID yaz + SAVE + REBOOT, yeni ID-də yoxla
 *     backup  N FAYL               saxlanılan parametrləri fayla (mətn: "ad xam_dəyər")
 *     restore N FAYL               fayldan yaz (sonra: save N)
 *     enable N | disable N | clear N | stop N
 *     move    N DƏRƏCƏ             MOVE_TO (trapesiya profili, vel_max / acc_max ilə)
 *     monitor N [SANİYƏ]           mövqe / vəziyyət / xəta, 10 Hz
 *     estop   [hold|off]
 *     ident   N [--volt V] [--travel DƏRƏCƏ] [--apply [--save]] [--yes]
 *                                  DC: motor + reduktorun identifikasiyası (R, L, Kt, J, sürtünmə, reduksiya,
 *                                  boşluq, istiqamətlər), konfiqurasiya ilə müqayisə; --apply nəticələri yazır.
 *                                  Oynaq ±travel hərəkət edir (default 15°): qravitasiyasız pozada edin
 *
 * Çıxış kodu: 0 = uğurlu, 1 = node cavab vermədi və ya rədd etdi, 2 = istifadə xətası.
 * Protokol: docs/PROTOCOL.md. Lövhənin işə salınma ardıcıllığı: docs/EMBEDDED.md.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>
#include <unistd.h>

#include "canif.h"
#include "canproto.h"
#include "motor_ctrl.h"
#include "node_sys.h"
#include "stepper_ctrl.h"

static canif_t *CI;
static int      RAW; /* -r: dəyərlər xam tam ədəd */

/* ------------------------------------------------------------------------- */
/* parametr cədvəli                                                          */

enum { P_RO = 1, P_HEX = 2, P_VER = 4, P_TEMP = 8 };

typedef struct {
    uint8_t     id;
    const char *name;
    const char *unit;
    double      scale; /* mühəndis dəyəri = xam × scale */
    unsigned    flags;
    const char *help;
} par_t;

static const par_t PARS[] = {
    {CP_PAR_STATUS_DIV, "status_div", "", 1, 0, "STATUS hər N-ci STREAM-ə"},
    {CP_PAR_MAX_JUMP, "max_jump", "°", 0.01, 0, "stream başlayanda icazə verilən fərq"},
    {CP_PAR_EXTRAP, "extrap", "", 1, 0, "stream kəsiləndə ekstrapolyasiya periodları"},
    {CP_PAR_VEL_MAX, "vel_max", "°/s", 0.01, 0, "maks. sürət"},
    {CP_PAR_ACC_MAX, "acc_max", "°/s²", 0.01, 0, "maks. təcil"},
    {CP_PAR_I_MAX, "i_max", "A", 0.001, 0, "cərəyan həddi (step: işləmə cərəyanı)"},
    {CP_PAR_POS_MIN, "pos_min", "°", 0.01, 0, "proqram limiti"},
    {CP_PAR_POS_MAX, "pos_max", "°", 0.01, 0, "proqram limiti"},
    {CP_PAR_BACKLASH, "backlash", "°", 0.01, 0, "reduktor boşluğu (oxu: öyrənilmiş b̂)"},
    {CP_PAR_BL_LEARN, "bl_learn", "", 0.001, 0, "boşluğun öyrənmə əmsalı 0..1"},
    {CP_PAR_OUT_ZERO, "out_zero", "count", 1, 0, "çıxış encoderinin 0° nöqtəsi (here = indiki yer)"},
    {CP_PAR_OUT_RAW, "out_raw", "count", 1, P_RO, "çıxış encoderinin xam dəyəri"},
    {CP_PAR_MOTOR_DIR, "motor_dir", "", 1, 0, "±1 motor encoderi / DIR pini"},
    {CP_PAR_OUT_DIR, "out_dir", "", 1, 0, "±1 çıxış encoderi"},
    {CP_PAR_FOLLOW_ERR, "follow_err", "°", 0.01, 0, "following error həddi"},
    {CP_PAR_CORR_MAX, "corr_max", "°", 0.01, 0, "ikili döngü düzəlişinin həddi"},
    {CP_PAR_ACC_STOP, "acc_stop", "°/s²", 0.01, 0, "QUICK_STOP təcili"},
    {CP_PAR_FEEDBACK, "feedback", "", 1, 0, "0 motor/açıq, 1 çıxış, 2 ikili"},
    {CP_PAR_BL_FRIC, "bl_fric", "A", 0.001, 0, "öyrənilmiş sürtünmə"},
    {CP_PAR_NODE_ID, "node_id", "", 1, 0, "CAN ID (SAVE + REBOOT-dan sonra)"},
    {CP_PAR_VBUS, "vbus", "V", 0.001, P_RO, "qida gərginliyi"},
    {CP_PAR_TEMP, "temp", "°C", 0.1, P_RO | P_TEMP, "lövhənin temperaturu"},
    {CP_PAR_TEMP_MAX, "temp_max", "°C", 0.1, 0, "OVERTEMP həddi"},
    {CP_PAR_RESET_CAUSE, "reset_cause", "", 1, P_RO | P_HEX, "son açılışın səbəbi"},
    {CP_PAR_CRASH_PC, "crash_pc", "", 1, P_RO | P_HEX, "son HardFault-un PC-si"},
    {CP_PAR_SYS_FLAGS, "sys_flags", "", 1, P_RO | P_HEX, "sistem bayraqları"},
    {CP_PAR_FW_VERSION, "fw_version", "", 1, P_RO | P_VER, "firmware versiyası"},
    {CP_PAR_ISR_LOAD, "isr_load", "", 1, P_RO | P_HEX, "ISR yükü ‰ | gecikmə sayı << 16"},
    {CP_PAR_CAN_ERR, "can_err", "", 1, P_RO | P_HEX, "TEC | REC << 8 | bus-off << 16"},
    {CP_PAR_RX_DROP, "rx_drop", "", 1, P_RO, "itən çərçivələr"},
    {CP_PAR_STACK_FREE, "stack_free", "B", 1, P_RO, "stekin toxunulmamış hissəsi"},
    {CP_PAR_ENC_ERR, "enc_err", "", 1, P_RO, "çıxış encoderinin xətaları"},
    {CP_PAR_BRAKE_REL, "brake_rel", "ms", 1, 0, "tormozun açılma vaxtı"},
    {CP_PAR_BRAKE_ENG, "brake_eng", "ms", 1, 0, "tormozun bağlanma vaxtı"},
    {CP_PAR_UPTIME, "uptime", "s", 1, P_RO, "açılışdan bəri"},
    {CP_PAR_GEAR, "gear", "", 0.001, 0, "reduksiya"},
    {CP_PAR_MOTOR_CPR, "motor_cpr", "", 1, 0, "DC: encoder count/dövr; step: tam addım/dövr"},
    {CP_PAR_MICROSTEPS, "microsteps", "", 1, 0, "step: 1..256"},
    {CP_PAR_R, "r", "Ω", 0.001, 0, "dolaq müqaviməti"},
    {CP_PAR_L, "l", "mH", 0.001, 0, "dolaq induktivliyi"},
    {CP_PAR_KT, "kt", "Nm/A", 1e-6, 0, "moment sabiti"},
    {CP_PAR_J_MOTOR, "j_motor", "kg·m²", 1e-9, 0, "rotorun ətaləti"},
    {CP_PAR_J_LOAD, "j_load", "kg·m²", 1e-9, 0, "yükün ətaləti (çıxış valı üzrə)"},
    {CP_PAR_I_TRIP, "i_trip", "A", 0.001, 0, "ani cərəyan qoruması"},
    {CP_PAR_VBUS_MIN, "vbus_min", "V", 0.001, 0, "UNDERVOLTAGE həddi"},
    {CP_PAR_VBUS_MAX, "vbus_max", "V", 0.001, 0, "OVERVOLTAGE həddi (0 = yoxdur)"},
    {CP_PAR_BW_CUR, "bw_cur", "Hz", 0.001, 0, "cərəyan döngüsünün zolağı"},
    {CP_PAR_BW_VEL, "bw_vel", "Hz", 0.001, 0, "sürət döngüsünün zolağı"},
    {CP_PAR_BW_POS, "bw_pos", "Hz", 0.001, 0, "mövqe döngüsünün zolağı"},
    {CP_PAR_BW_CORR, "bw_corr", "Hz", 0.001, 0, "ikili döngü düzəlişinin zolağı"},
    {CP_PAR_BW_OBS, "bw_obs", "Hz", 0.001, 0, "sürət müşahidəçisinin zolağı"},
    {CP_PAR_DUTY_MAX, "duty_max", "", 0.001, 0, "maks. PWM doldurma əmsalı"},
    {CP_PAR_BL_KEEP, "bl_keep", "A", 0.001, 0, "öyrənilmiş \"saxla\" həddi"},
    /* identifikasiya (ident N): nəticələr motor valında, son icranın */
    {CP_PAR_ID_STATE, "id_state", "", 1, P_RO | P_HEX, "vəziyyət | xəta << 8 | irəliləyiş % << 16"},
    {CP_PAR_ID_VOLT, "id_volt", "V", 0.001, 0, "test gərginliyi (0 = avto)"},
    {CP_PAR_ID_TRAVEL, "id_travel", "°", 0.01, 0, "çıxışın hər tərəfə yolu"},
    {CP_PAR_ID_R, "id_r", "Ω", 0.001, P_RO, "ölçülmüş R"},
    {CP_PAR_ID_L, "id_l", "mH", 0.001, P_RO, "ölçülmüş L"},
    {CP_PAR_ID_KT, "id_kt", "Nm/A", 1e-6, P_RO, "ölçülmüş Kt (= Ke)"},
    {CP_PAR_ID_J, "id_j", "kg·m²", 1e-9, P_RO, "tam ətalət motor valında"},
    {CP_PAR_ID_TC, "id_tc", "Nm", 1e-6, P_RO, "Coulomb sürtünməsi"},
    {CP_PAR_ID_B, "id_b", "Nm·s/rad", 1e-9, P_RO, "özlü sürtünmə"},
    {CP_PAR_ID_TG, "id_tg", "Nm", 1e-6, P_RO, "sabit yük (qravitasiya)"},
    {CP_PAR_ID_GEAR, "id_gear", "", 0.001, P_RO, "ölçülmüş reduksiya (0 = çıxış encoderi yoxdur)"},
    {CP_PAR_ID_BACKLASH, "id_backlash", "°", 0.01, P_RO, "itirilmiş hərəkət (-0.01 = ölçülmədi)"},
    {CP_PAR_ID_MOTOR_DIR, "id_motor_dir", "", 1, P_RO, "motor_dir-in düzgün dəyəri"},
    {CP_PAR_ID_OUT_DIR, "id_out_dir", "", 1, P_RO, "out_dir-in düzgün dəyəri (0 = ölçülmədi)"},
    {CP_PAR_ID_VD, "id_vd", "V", 0.001, P_RO, "körpünün ölü vaxtı + fırça düşküsü"},
    {CP_PAR_ID_IOFF, "id_ioff", "A", 0.001, P_RO, "cərəyan sensorunun qalıq ofseti"},
    {CP_PAR_ID_FIT, "id_fit", "V", 0.001, P_RO, "elektrik modelinin rms qalığı"},
};
#define N_PARS (sizeof PARS / sizeof PARS[0])

static const par_t *par_by_id(uint8_t id)
{
    for (size_t k = 0; k < N_PARS; k++) {
        if (PARS[k].id == id) {
            return &PARS[k];
        }
    }
    return NULL;
}

static const par_t *par_lookup(const char *s)
{
    for (size_t k = 0; k < N_PARS; k++) {
        if (strcasecmp(PARS[k].name, s) == 0) {
            return &PARS[k];
        }
    }
    char         *end;
    unsigned long v = strtoul(s, &end, 0);
    if (*s != '\0' && *end == '\0' && v <= 0xFFu) {
        return par_by_id((uint8_t)v);
    }
    return NULL;
}

static bool is_persisted(uint8_t dev, uint8_t id)
{
    const uint8_t *p = (dev == CP_DEV_DC) ? NSYS_PERSIST_DC : NSYS_PERSIST_STEP;
    const size_t   n = (dev == CP_DEV_DC) ? NSYS_N_PERSIST_DC : NSYS_N_PERSIST_STEP;
    for (size_t k = 0; k < n; k++) {
        if (p[k] == id) {
            return true;
        }
    }
    return false;
}

static void fmt_value(const par_t *p, int32_t v, char *buf, size_t len)
{
    if (RAW || p == NULL) {
        snprintf(buf, len, "%d", (int)v);
    } else if (p->flags & P_VER) {
        snprintf(buf, len, "%u.%u.%u", (unsigned)v >> 16 & 0xFFu, (unsigned)v >> 8 & 0xFFu, (unsigned)v & 0xFFu);
    } else if (p->flags & P_HEX) {
        snprintf(buf, len, "0x%08X", (unsigned)v);
    } else if ((p->flags & P_TEMP) && v == INT32_MIN) {
        snprintf(buf, len, "sensor yoxdur");
    } else if (p->scale == 1.0) {
        snprintf(buf, len, "%d%s%s", (int)v, *p->unit ? " " : "", p->unit);
    } else {
        snprintf(buf, len, "%.6g %s", (double)v * p->scale, p->unit);
    }
}

/* UTF-8 mətni w sütuna tamamla (printf-in %-Ns baytları sayır: "ə" iki baytdır) */
static void pad(const char *t, int w)
{
    int cols = 0;
    for (const unsigned char *c = (const unsigned char *)t; *c; c++) {
        cols += (*c & 0xC0u) != 0x80u;
    }
    fputs(t, stdout);
    for (; cols < w; cols++) {
        putchar(' ');
    }
}

static void label(const char *t)
{
    fputs("  ", stdout);
    pad(t, 15);
}

/* ------------------------------------------------------------------------- */
/* CAN sorğu / cavab                                                         */

static int64_t now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static void send(const cp_frame_t *f)
{
    if (canif_send(CI, f) != 0) {
        fprintf(stderr, "node_tool: göndərmə xətası (CAN adapterinin növbəsi dolub?)\n");
    }
}

typedef bool (*match_fn)(const cp_frame_t *f, const void *ctx);

/* id-si uyğun gələn (və match qəbul edən) ilk çərçivəni gözlə */
static bool wait_frame(uint16_t id, match_fn m, const void *ctx, cp_frame_t *out, int64_t deadline)
{
    for (;;) {
        const int64_t rem = deadline - now_ms();
        if (rem <= 0) {
            return false;
        }
        cp_frame_t f;
        const int  r = canif_recv(CI, &f, (long)rem * 1000L);
        if (r < 0) {
            return false;
        }
        if (r == 1 && f.id == id && (m == NULL || m(&f, ctx))) {
            *out = f;
            return true;
        }
    }
}

static bool m_presp(const cp_frame_t *f, const void *ctx)
{
    cp_presp_t p;
    return cp_dec_presp(f, &p) && p.param == *(const uint8_t *)ctx;
}

static bool m_ack(const cp_frame_t *f, const void *ctx)
{
    cp_ack_t a;
    return cp_dec_ack(f, &a) && a.op == *(const uint8_t *)ctx;
}

/* 1 = cavab var (out), 0 = cavab yoxdur */
static int param_xfer(uint8_t node, bool write, uint8_t id, int32_t v, cp_presp_t *out)
{
    cp_frame_t      f, r;
    const cp_preq_t q = {write, id, v};
    cp_enc_preq(&f, node, &q);
    for (int t = 0; t < 3; t++) {
        send(&f);
        if (wait_frame(CP_ID(CP_FUNC_PRESP, node), m_presp, &id, &r, now_ms() + 100)) {
            return cp_dec_presp(&r, out) ? 1 : 0;
        }
    }
    return 0;
}

/* ACK nəticəsi, cavab yoxdursa -1. resend_ms: təkrar göndərmə aralığı (node təkrarı tanıyır) */
static int command(uint8_t node, uint8_t op, int32_t arg, int timeout_ms, int resend_ms)
{
    cp_frame_t     f, r;
    const cp_cmd_t c = {op, CP_MODE_POSITION, arg};
    cp_enc_cmd(&f, node, &c);
    const int64_t end = now_ms() + timeout_ms;
    while (now_ms() < end) {
        send(&f);
        int64_t until = now_ms() + resend_ms;
        if (until > end) {
            until = end;
        }
        if (wait_frame(CP_ID(CP_FUNC_ACK, node), m_ack, &op, &r, until)) {
            cp_ack_t a;
            (void)cp_dec_ack(&r, &a);
            return a.result;
        }
    }
    return -1;
}

static bool get_info(uint8_t node, cp_info_t *inf, int timeout_ms)
{
    cp_frame_t     f, r;
    const cp_cmd_t c = {CP_CMD_REQ_INFO, 0, 0};
    cp_enc_cmd(&f, node, &c);
    const int64_t end = now_ms() + timeout_ms;
    while (now_ms() < end) {
        send(&f);
        int64_t until = now_ms() + 100;
        if (until > end) {
            until = end;
        }
        if (wait_frame(CP_ID(CP_FUNC_INFO, node), NULL, NULL, &r, until)) {
            return cp_dec_info(&r, inf);
        }
    }
    return false;
}

static const char *result_str(int r)
{
    switch (r) {
    case -1: return "cavab yoxdur";
    case CP_OK: return "OK";
    case CP_ERR_ARG: return "ERR_ARG (dəyər diapazondan kənardır / yalnız oxu)";
    case CP_ERR_STATE: return "ERR_STATE (oynaq aktivdir və ya node məşğuldur)";
    case CP_ERR_FAULT: return "ERR_FAULT (əvvəl: clear)";
    case CP_ERR_UNSUPPORTED: return "ERR_UNSUPPORTED (bu node-da yoxdur)";
    default: return "naməlum";
    }
}

/* ------------------------------------------------------------------------- */
/* dekodlama                                                                 */

static const char *dev_str(uint8_t d)
{
    return d == CP_DEV_DC ? "DC (fırçalı, ikili döngü)" : d == CP_DEV_STEPPER ? "step (TMC2209)" : "naməlum";
}

static void state_str(uint8_t s, char *buf, size_t len)
{
    snprintf(buf, len, "%s%s%s%s%s%s", (s & CP_ST_ENABLED) ? "ENABLED " : "off ", (s & CP_ST_FAULT) ? "FAULT " : "",
             (s & CP_ST_STREAMING) ? "STREAMING " : "", (s & CP_ST_TIMEOUT) ? "TIMEOUT " : "",
             (s & CP_ST_REJECTED) ? "REJECTED " : "", (s & CP_ST_MOVING) ? "MOVING " : "");
}

typedef struct {
    uint32_t    bit;
    const char *name;
    const char *hint;
} bit_t;

static const bit_t FAULT_DC[] = {
    {MC_FAULT_OVERCURRENT, "OVERCURRENT", "cərəyan i_trip-i keçdi: qısa qapanma, i_trip çox kiçik, cərəyan döngüsü qeyri-sabit (r/l/bw_cur)"},
    {MC_FAULT_UNDERVOLTAGE, "UNDERVOLTAGE", "Vbus < vbus_min: qida bloku, kabel, qoruyucu"},
    {MC_FAULT_FOLLOWING, "FOLLOWING", "mövqe xətası follow_err-i keçdi: yük çox ağır, i_max kiçik, motor_dir səhv"},
    {MC_FAULT_OUT_ENCODER, "OUT_ENCODER", "çıxış encoderi etibarsız: kabel, maqnit məsafəsi (info: enc_err)"},
    {MC_FAULT_CORR_LIMIT, "CORR_LIMIT", "ikili döngü düzəlişi corr_max-a çatdı: out_dir / gear / out_zero səhvdir?"},
    {MC_FAULT_DRIVER, "DRIVER", "gate driver nFAULT (BKIN), HSE yoxdur və ya cərəyan sensoru sıfırı pisdir"},
    {MC_FAULT_OVERTEMP, "OVERTEMP", "temperatur temp_max-ı keçdi və ya NTC qırıqdır"},
    {MC_FAULT_OVERVOLTAGE, "OVERVOLTAGE", "Vbus > vbus_max: rekuperasiya (tormozlama enerjisi), qida bloku"},
};
static const bit_t FAULT_STEP[] = {
    {SC_FAULT_UNDERVOLTAGE, "UNDERVOLTAGE", "Vbus < 10 V: qida bloku, kabel"},
    {SC_FAULT_FOLLOWING, "FOLLOWING", "addım itkisi (çıxış encoderi ilə): yük ağır, i_max kiçik, acc_max böyük"},
    {SC_FAULT_OUT_ENCODER, "OUT_ENCODER", "çıxış encoderi etibarsız: kabel, maqnit"},
    {SC_FAULT_CORR_LIMIT, "CORR_LIMIT", "ikili döngü düzəlişi limitdə: out_dir / gear səhvdir?"},
    {SC_FAULT_DRIVER, "DRIVER", "TMC2209: DIAG, həddən artıq qızma, qısa qapanma və ya UART əlaqəsi yoxdur"},
    {SC_FAULT_OVERTEMP, "OVERTEMP", "temperatur həddi və ya NTC qırıqdır"},
    {SC_FAULT_OVERVOLTAGE, "OVERVOLTAGE", "Vbus > 32 V"},
};
static const bit_t RST_BITS[] = {
    {CP_RST_POWER, "POWER", "qida açıldı"},
    {CP_RST_PIN, "PIN", "NRST düyməsi / proqramlayıcı"},
    {CP_RST_BROWNOUT, "BROWNOUT", "qida gərginliyi düşdü (BOR 2.7 V): 3.3 V tənzimləyicini və 24 V-u yoxlayın"},
    {CP_RST_SOFTWARE, "SOFTWARE", "REBOOT komandası"},
    {CP_RST_WATCHDOG, "WATCHDOG", "IWDG: ISR və ya əsas döngü dondu — firmware xətası, bildirin"},
    {CP_RST_CRASH, "CRASH", "HardFault / NMI: crash_pc-yə baxın (arm-none-eabi-addr2line -e node_*.elf PC)"},
    {CP_RST_LOWPOWER, "LOWPOWER", ""},
    {CP_RST_WWDG, "WWDG", ""},
};
static const bit_t SYS_BITS[] = {
    {CP_SYS_PARAMS_LOADED, "PARAMS_LOADED", "flash-dan parametrlər yükləndi"},
    {CP_SYS_PARAMS_REJECT, "PARAMS_REJECT", "flash-dakı bəzi parametrlər qəbul edilmədi (başqa lövhənin qeydi?) — dump, düzəlt, save"},
    {CP_SYS_STORE_ERR, "STORE_ERR", "flash yazma/silmə xətası — lövhəni dəyişin"},
    {CP_SYS_HSE_FAIL, "HSE_FAIL", "8 MHz kvars işə düşmədi: CAN bit vaxtı dəqiq deyil, ENABLE bloklanıb"},
    {CP_SYS_CAN_SELFTEST, "CAN_SELFTEST", "CAN loopback özünü yoxlama keçmədi (bxCAN / saat)"},
    {CP_SYS_ISENSE_FAIL, "ISENSE_FAIL", "cərəyan sensorunun sıfırı 2048±200 xaricindədir: sensor / op-amp / 3.3 V ref"},
    {CP_SYS_DRV_COMM, "DRV_COMM", "TMC2209 UART cavab vermir: PA2 xətti, 1 kΩ rezistor, VM qidası"},
    {CP_SYS_NOT_READY, "NOT_READY", "kalibrləmə / sürücü konfiqurasiyası gedir"},
    {CP_SYS_SAVE_BUSY, "SAVE_BUSY", "flash yazısı gedir"},
    {CP_SYS_TEMP_SENSOR, "TEMP_SENSOR", "NTC qırıq və ya qısa qapanıb (OVERTEMP kimi işlənir)"},
};

static void print_bits(const char *title, uint32_t v, const bit_t *b, size_t n, bool hints)
{
    label(title);
    printf("0x%08X", (unsigned)v);
    if (v == 0u) {
        printf("  —\n");
        return;
    }
    printf("\n");
    for (size_t k = 0; k < n; k++) {
        if (v & b[k].bit) {
            printf("      %-14s %s\n", b[k].name, hints ? b[k].hint : "");
        }
    }
}

/* ------------------------------------------------------------------------- */
/* komandalar                                                                */

static int parse_node(const char *s)
{
    char *end;
    long  v = strtol(s, &end, 0);
    if (*s == '\0' || *end != '\0' || v < (long)CP_NODE_MIN || v > (long)CP_NODE_MAX) {
        fprintf(stderr, "node_tool: node ID 1..126 olmalıdır: %s\n", s);
        return -1;
    }
    return (int)v;
}

static bool read_par(uint8_t node, uint8_t id, int32_t *v)
{
    cp_presp_t r;
    if (param_xfer(node, false, id, 0, &r) != 1 || r.result != CP_OK) {
        return false;
    }
    *v = r.value;
    return true;
}

static int cmd_scan(void)
{
    static cp_info_t info[CP_NODE_MAX + 1];
    bool             found[CP_NODE_MAX + 1] = {false};
    int              n                      = 0;
    for (unsigned id = CP_NODE_MIN; id <= CP_NODE_MAX; id++) {
        cp_frame_t     f;
        const cp_cmd_t c = {CP_CMD_REQ_INFO, 0, 0};
        cp_enc_cmd(&f, (uint8_t)id, &c);
        send(&f);
        usleep(200); /* adapterin növbəsini doldurmamaq üçün */
    }
    const int64_t end = now_ms() + 1200; /* + node-ların 1 Hz INFO-su */
    for (;;) {
        const int64_t rem = end - now_ms();
        if (rem <= 0) {
            break;
        }
        cp_frame_t f;
        if (canif_recv(CI, &f, (long)rem * 1000L) != 1 || CP_ID_FUNC(f.id) != CP_FUNC_INFO) {
            continue;
        }
        cp_info_t     i;
        const uint8_t id = CP_ID_NODE(f.id);
        if (!cp_dec_info(&f, &i) || id < CP_NODE_MIN || id > CP_NODE_MAX || found[id]) {
            continue;
        }
        found[id] = true;
        info[id]  = i;
        n++;
    }
    printf("node  ");
    pad("növ", 27);
    pad("vəziyyət", 20);
    printf("mövqe\n");
    for (unsigned id = CP_NODE_MIN; id <= CP_NODE_MAX; id++) {
        if (!found[id]) {
            continue;
        }
        char st[96];
        state_str(info[id].state, st, sizeof st);
        printf("%-5u ", id);
        pad(dev_str(info[id].dev_type), 27);
        pad(st, 20);
        printf("%.2f°%s\n", info[id].pos * 0.01, info[id].fault ? "  (xəta var: info)" : "");
    }
    printf("%d node tapıldı\n", n);
    return n > 0 ? 0 : 1;
}

static int cmd_info(uint8_t node)
{
    cp_info_t inf;
    if (!get_info(node, &inf, 500)) {
        fprintf(stderr, "node %u cavab vermir (ID, CAN kabeli, 120 Ω terminator, bitrate 1 Mbit/s?)\n", node);
        return 1;
    }
    char st[96];
    state_str(inf.state, st, sizeof st);
    printf("node %u: %s, protokol v%u\n", node, dev_str(inf.dev_type), inf.proto_ver);
    label("vəziyyət");
    printf("%s\n", st);
    label("mövqe");
    printf("%.2f°\n", inf.pos * 0.01);
    if (inf.dev_type == CP_DEV_DC) {
        print_bits("xəta", inf.fault, FAULT_DC, sizeof FAULT_DC / sizeof FAULT_DC[0], true);
    } else {
        print_bits("xəta", inf.fault, FAULT_STEP, sizeof FAULT_STEP / sizeof FAULT_STEP[0], true);
    }

    int32_t v;
    if (read_par(node, CP_PAR_FW_VERSION, &v)) {
        char buf[64];
        fmt_value(par_by_id(CP_PAR_FW_VERSION), v, buf, sizeof buf);
        label("firmware");
        printf("%s\n", buf);
    }
    if (read_par(node, CP_PAR_UPTIME, &v)) {
        label("işləmə vaxtı");
        printf("%d s\n", (int)v);
    }
    if (read_par(node, CP_PAR_RESET_CAUSE, &v)) {
        print_bits("reset səbəbi", (uint32_t)v, RST_BITS, sizeof RST_BITS / sizeof RST_BITS[0], true);
        int32_t pc;
        if (((uint32_t)v & CP_RST_CRASH) && read_par(node, CP_PAR_CRASH_PC, &pc)) {
            printf("      crash_pc = 0x%08X\n", (unsigned)pc);
        }
    }
    if (read_par(node, CP_PAR_SYS_FLAGS, &v)) {
        print_bits("sistem", (uint32_t)v, SYS_BITS, sizeof SYS_BITS / sizeof SYS_BITS[0], true);
    }
    int32_t vmin = 0, vmax = 0;
    if (read_par(node, CP_PAR_VBUS, &v)) {
        label("Vbus");
        printf("%.2f V", v * 0.001);
        if (read_par(node, CP_PAR_VBUS_MIN, &vmin) && read_par(node, CP_PAR_VBUS_MAX, &vmax)) {
            if (vmax > 0) {
                printf("   (hədlər %.1f .. %.1f V)", vmin * 0.001, vmax * 0.001);
            } else {
                printf("   (min %.1f V)", vmin * 0.001);
            }
        }
        printf("\n");
    }
    if (read_par(node, CP_PAR_TEMP, &v)) {
        int32_t tm = 0;
        if (v == INT32_MIN) {
            label("temperatur");
            printf("sensor yoxdur\n");
        } else {
            label("temperatur");
            printf("%.1f °C", v * 0.1);
            if (read_par(node, CP_PAR_TEMP_MAX, &tm)) {
                printf("   (hədd %.1f °C)", tm * 0.1);
            }
            printf("\n");
        }
    }
    if (read_par(node, CP_PAR_ISR_LOAD, &v)) {
        const unsigned load = (unsigned)v & 0xFFFFu, ovr = (unsigned)v >> 16;
        label("ISR yükü");
        printf("maks. %.1f%%, gecikmə %u%s\n", load * 0.1, ovr,
               ovr ? "  ← ISR növbəti triggerə çatmayıb: bildirin" : load > 800 ? "  ← ehtiyat azdır" : "");
    }
    if (read_par(node, CP_PAR_CAN_ERR, &v)) {
        const unsigned tec = (unsigned)v & 0xFFu, rec = (unsigned)v >> 8 & 0xFFu, boff = (unsigned)v >> 16;
        label("CAN xətaları");
        printf("TEC %u, REC %u, bus-off %u%s\n", tec, rec, boff,
               (tec > 96 || rec > 96 || boff) ? "  ← kabel / terminator / bitrate" : "");
    }
    if (read_par(node, CP_PAR_RX_DROP, &v)) {
        label("itən çərçivə");
        printf("%d%s\n", (int)v, v ? "  ← bus yükü / ISR gecikməsi" : "");
    }
    if (read_par(node, CP_PAR_STACK_FREE, &v)) {
        label("stek ehtiyatı");
        printf("%d B%s\n", (int)v, v < 1024 ? "  ← az: bildirin" : "");
    }
    if (read_par(node, CP_PAR_ENC_ERR, &v)) {
        label("encoder xəta");
        printf("%d\n", (int)v);
    }
    return 0;
}

static int cmd_dump(uint8_t node)
{
    cp_info_t inf;
    if (!get_info(node, &inf, 500)) {
        fprintf(stderr, "node %u cavab vermir\n", node);
        return 1;
    }
    printf("node %u: %s   (* = SAVE ilə flash-a yazılır)\n", node, dev_str(inf.dev_type));
    for (size_t k = 0; k < N_PARS; k++) {
        cp_presp_t r;
        if (param_xfer(node, false, PARS[k].id, 0, &r) != 1) {
            printf("  0x%02X %-12s   cavab yoxdur\n", PARS[k].id, PARS[k].name);
            continue;
        }
        if (r.result != CP_OK) {
            continue; /* bu node-da yoxdur (məs. DC-də microsteps) */
        }
        char buf[64];
        fmt_value(&PARS[k], r.value, buf, sizeof buf);
        printf("  0x%02X %-12s %c ", PARS[k].id, PARS[k].name, is_persisted(inf.dev_type, PARS[k].id) ? '*' : ' ');
        pad(buf, 22);
        printf(" %s%s\n", PARS[k].help, (PARS[k].flags & P_RO) ? " [yalnız oxu]" : "");
    }
    return 0;
}

static int cmd_get(uint8_t node, int argc, char **argv)
{
    int rc = 0;
    for (int k = 0; k < argc; k++) {
        const par_t *p = par_lookup(argv[k]);
        if (p == NULL) {
            fprintf(stderr, "naməlum parametr: %s\n", argv[k]);
            return 2;
        }
        cp_presp_t r;
        if (param_xfer(node, false, p->id, 0, &r) != 1) {
            printf("%s: cavab yoxdur\n", p->name);
            rc = 1;
        } else if (r.result != CP_OK) {
            printf("%s: %s\n", p->name, result_str(r.result));
            rc = 1;
        } else {
            char buf[64];
            fmt_value(p, r.value, buf, sizeof buf);
            printf("%s = %s\n", p->name, buf);
        }
    }
    return rc;
}

static bool parse_value(const par_t *p, const char *s, int32_t *out)
{
    if (p->id == CP_PAR_OUT_ZERO && strcasecmp(s, "here") == 0) {
        *out = -1;
        return true;
    }
    char *end;
    if (RAW || p->scale == 1.0 || (p->flags & (P_HEX | P_VER))) {
        const long long v = strtoll(s, &end, 0);
        if (*s == '\0' || *end != '\0' || v < INT32_MIN || v > INT32_MAX) {
            return false;
        }
        *out = (int32_t)v;
        return true;
    }
    const double v = strtod(s, &end);
    if (*s == '\0' || *end != '\0' || !isfinite(v)) {
        return false;
    }
    const double raw = round(v / p->scale);
    if (raw < (double)INT32_MIN || raw > (double)INT32_MAX) {
        return false;
    }
    *out = (int32_t)raw;
    return true;
}

static int write_par(uint8_t node, const par_t *p, int32_t v, bool verbose)
{
    cp_presp_t r;
    if (param_xfer(node, true, p->id, v, &r) != 1) {
        printf("%s: cavab yoxdur\n", p->name);
        return 1;
    }
    char buf[64];
    fmt_value(p, r.value, buf, sizeof buf);
    if (r.result != CP_OK) {
        printf("%s: %s, dəyər dəyişmədi: %s\n", p->name, result_str(r.result), buf);
        return 1;
    }
    if (verbose) {
        printf("%s = %s\n", p->name, buf);
    }
    return 0;
}

static int cmd_set(uint8_t node, int argc, char **argv)
{
    if (argc == 0 || argc % 2 != 0) {
        fprintf(stderr, "istifadə: set N PAR DƏYƏR [PAR DƏYƏR ...]\n");
        return 2;
    }
    int rc = 0;
    for (int k = 0; k < argc; k += 2) {
        const par_t *p = par_lookup(argv[k]);
        int32_t      v;
        if (p == NULL) {
            fprintf(stderr, "naməlum parametr: %s\n", argv[k]);
            return 2;
        }
        if (p->flags & P_RO) {
            fprintf(stderr, "%s yalnız oxunur\n", p->name);
            return 2;
        }
        if (!parse_value(p, argv[k + 1], &v)) {
            fprintf(stderr, "%s: dəyər oxunmadı: %s\n", p->name, argv[k + 1]);
            return 2;
        }
        rc |= write_par(node, p, v, true);
    }
    if (rc == 0) {
        printf("(flash-a yazmaq üçün: save %u)\n", node);
    }
    return rc;
}

static int simple_cmd(uint8_t node, uint8_t op, int32_t arg, const char *what, int timeout_ms, int resend_ms)
{
    const int r = command(node, op, arg, timeout_ms, resend_ms);
    printf("%s: %s\n", what, result_str(r));
    return r == CP_OK ? 0 : 1;
}

static bool read_par(uint8_t node, uint8_t id, int32_t *v);

/* Reboot-dan sonra node gözlənilən ID-də deyilsə (RESET_PARAMS → default ID, saxlanılmamış NODE_ID ...):
 * bus-da yenicə proqram reseti olmuş (SOFTWARE, uptime ≤ 3 s) node-u tap. 0 = tapılmadı. */
static uint8_t find_rebooted(void)
{
    bool seen[CP_NODE_MAX + 1] = {false};
    for (unsigned id = CP_NODE_MIN; id <= CP_NODE_MAX; id++) {
        cp_frame_t     f;
        const cp_cmd_t c = {CP_CMD_REQ_INFO, 0, 0};
        cp_enc_cmd(&f, (uint8_t)id, &c);
        send(&f);
        usleep(200);
    }
    const int64_t end = now_ms() + 300;
    cp_frame_t    f;
    while (now_ms() < end) {
        if (canif_recv(CI, &f, 50000) == 1 && CP_ID_FUNC(f.id) == CP_FUNC_INFO) {
            seen[CP_ID_NODE(f.id)] = true;
        }
    }
    for (unsigned id = CP_NODE_MIN; id <= CP_NODE_MAX; id++) {
        int32_t up = 0, cause = 0;
        if (seen[id] && read_par((uint8_t)id, CP_PAR_UPTIME, &up) && up <= 3 &&
            read_par((uint8_t)id, CP_PAR_RESET_CAUSE, &cause) && ((uint32_t)cause & CP_RST_SOFTWARE)) {
            return (uint8_t)id;
        }
    }
    return 0u;
}

/* REBOOT, sonra node-un yenidən qalxmasını (new_id-də) gözlə */
static int do_reboot(uint8_t node, uint8_t new_id)
{
    const int r = command(node, CP_CMD_REBOOT, 0, 600, 200);
    printf("reboot: %s\n", result_str(r));
    if (r != CP_OK) {
        return 1;
    }
    usleep(100000); /* 20 ms sonra reset + açılış */
    cp_info_t inf;
    if (!get_info(new_id, &inf, 1500)) {
        const uint8_t other = find_rebooted();
        if (other == 0u) {
            printf("node %u qalxmadı (və bus-da yenicə reset olmuş node yoxdur)\n", new_id);
            return 1;
        }
        printf("node %u ID-də yox, ID %u-də qalxdı (flash-dakı NODE_ID və ya lövhənin default ID-si)\n", new_id, other);
        new_id = other;
    }
    int32_t cause = 0;
    if (read_par(new_id, CP_PAR_RESET_CAUSE, &cause)) {
        printf("node %u qalxdı, reset səbəbi 0x%X%s\n", new_id, (unsigned)cause,
               ((uint32_t)cause & CP_RST_SOFTWARE) ? " (SOFTWARE)" : "  ← gözlənilən SOFTWARE deyil");
    }
    int32_t fl = 0;
    if (read_par(new_id, CP_PAR_SYS_FLAGS, &fl) && ((uint32_t)fl & CP_SYS_PARAMS_REJECT)) {
        printf("DİQQƏT: PARAMS_REJECT — flash-dakı bəzi parametrlər qəbul edilmədi (info %u)\n", new_id);
        return 1;
    }
    return 0;
}

static int cmd_set_id(uint8_t node, uint8_t new_id)
{
    cp_info_t inf;
    if (new_id != node && get_info(new_id, &inf, 300)) {
        fprintf(stderr, "ID %u artıq bus-da var: əvvəl o node-u başqa ID-yə keçirin\n", new_id);
        return 1;
    }
    if (write_par(node, par_by_id(CP_PAR_NODE_ID), new_id, true) != 0) {
        return 1;
    }
    if (simple_cmd(node, CP_CMD_SAVE, 0, "save", 3000, 500) != 0) {
        return 1;
    }
    return do_reboot(node, new_id);
}

static int cmd_backup(uint8_t node, const char *path)
{
    cp_info_t inf;
    if (!get_info(node, &inf, 500)) {
        fprintf(stderr, "node %u cavab vermir\n", node);
        return 1;
    }
    FILE *fp = fopen(path, "w");
    if (fp == NULL) {
        fprintf(stderr, "%s: %s\n", path, strerror(errno));
        return 1;
    }
    const uint8_t *list = (inf.dev_type == CP_DEV_DC) ? NSYS_PERSIST_DC : NSYS_PERSIST_STEP;
    const size_t   n    = (inf.dev_type == CP_DEV_DC) ? NSYS_N_PERSIST_DC : NSYS_N_PERSIST_STEP;
    int32_t        fw   = 0;
    (void)read_par(node, CP_PAR_FW_VERSION, &fw);
    fprintf(fp, "# node_tool backup: node %u, %s, firmware %u.%u.%u\n# ad xam_dəyər\n", node, dev_str(inf.dev_type),
            (unsigned)fw >> 16 & 0xFFu, (unsigned)fw >> 8 & 0xFFu, (unsigned)fw & 0xFFu);
    fprintf(fp, "dev_type %u\n", inf.dev_type);
    int cnt = 0, rc = 0;
    for (size_t k = 0; k < n; k++) {
        const par_t *p = par_by_id(list[k]);
        cp_presp_t   r;
        if (param_xfer(node, false, list[k], 0, &r) != 1) {
            fprintf(stderr, "0x%02X: cavab yoxdur\n", list[k]);
            rc = 1;
            continue;
        }
        if (r.result != CP_OK) {
            continue; /* hələ öyrənilməyib (bl_fric, bl_keep) və ya bu lövhədə yoxdur */
        }
        fprintf(fp, "%s %d\n", p != NULL ? p->name : "?", (int)r.value);
        cnt++;
    }
    fclose(fp);
    printf("%d parametr yazıldı: %s\n", cnt, path);
    return rc;
}

static int cmd_restore(uint8_t node, const char *path)
{
    cp_info_t inf;
    if (!get_info(node, &inf, 500)) {
        fprintf(stderr, "node %u cavab vermir\n", node);
        return 1;
    }
    FILE *fp = fopen(path, "r");
    if (fp == NULL) {
        fprintf(stderr, "%s: %s\n", path, strerror(errno));
        return 1;
    }
    char line[160];
    int  rc = 0, cnt = 0;
    /* iki keçid: i_max ≤ i_trip kimi asılılıqlar ardıcıllıqdan asılı olmasın (node_sys yükləməsi kimi) */
    for (int pass = 0; pass < 2; pass++) {
        rewind(fp);
        int ln = 0;
        cnt    = 0;
        int bad = 0;
        while (fgets(line, sizeof line, fp) != NULL) {
            ln++;
            char name[48];
            long v;
            if (line[0] == '#' || sscanf(line, "%47s %ld", name, &v) != 2) {
                continue;
            }
            if (strcmp(name, "dev_type") == 0) {
                if ((uint8_t)v != inf.dev_type) {
                    fprintf(stderr, "%s başqa növ lövhənin backup-ıdır (%s), node %u: %s\n", path, dev_str((uint8_t)v),
                            node, dev_str(inf.dev_type));
                    fclose(fp);
                    return 1;
                }
                continue;
            }
            if (strcmp(name, "node_id") == 0) {
                continue; /* ID-ni dəyişmək: set-id (backup başqa lövhəyə köçürülə bilsin) */
            }
            const par_t *p = par_lookup(name);
            if (p == NULL) {
                fprintf(stderr, "%s:%d: naməlum parametr %s\n", path, ln, name);
                bad++;
                continue;
            }
            cp_presp_t r   = {0, 0, 0};
            const int  got = param_xfer(node, true, p->id, (int32_t)v, &r);
            if (got != 1 || r.result != CP_OK) {
                if (pass == 1) {
                    fprintf(stderr, "%s: yazılmadı (%s)\n", p->name, result_str(got != 1 ? -1 : r.result));
                }
                bad++;
                continue;
            }
            cnt++;
        }
        rc = bad ? 1 : 0;
    }
    fclose(fp);
    printf("%d parametr yazıldı%s. Flash-a: save %u\n", cnt, rc ? " (bəziləri yox)" : "", node);
    return rc;
}

static int cmd_monitor(uint8_t node, double secs)
{
    const int64_t end = now_ms() + (int64_t)(secs * 1000.0);
    while (now_ms() < end) {
        cp_info_t inf;
        if (get_info(node, &inf, 100)) {
            char st[96];
            state_str(inf.state, st, sizeof st);
            printf("%10.2f°  %-28s xəta 0x%02X\n", inf.pos * 0.01, st, inf.fault);
        } else {
            printf("cavab yoxdur\n");
        }
        fflush(stdout);
        usleep(100000);
    }
    return 0;
}

/* ------------------------------------------------------------------------- */
/* identifikasiya                                                            */

static volatile sig_atomic_t g_stop;

static void on_signal(int sig)
{
    (void)sig;
    g_stop = 1;
}

static const struct {
    const char *name;
    const char *hint;
} IDENT_ERR[] = {
    [CP_IDE_OK]       = {"OK", ""},
    [CP_IDE_ABORT]    = {"ABORT", "DISABLE / ESTOP / xəta ilə dayandırıldı (info N: xəta bitləri)"},
    [CP_IDE_CURRENT]  = {"CURRENT", "cərəyan həddində qaldı, rotor fırlanmır: tormoz bağlıdır, mexanika ilişib, i_max çox kiçikdir"},
    [CP_IDE_NOMOTION] = {"NOMOTION", "motor encoderi hərəkət görmür: encoder kabeli / qidası, motor_cpr, tormoz"},
    [CP_IDE_STEADY]   = {"STEADY", "sabit sürətə çatmadı: --travel-i artırın və ya --volt-u dəyişin; yük çox ağırdır"},
    [CP_IDE_ISENSE]   = {"ISENSE", "cərəyan gərginliyin əksinə dəyişir: cərəyan sensorunun polaritəsi tərsdir (aparat)"},
    [CP_IDE_FIT]      = {"FIT", "ölçmələr ziddiyyətlidir: encoder sürüşməsi, səs-küy, Vbus dalğalanması; təkrarlayın"},
    [CP_IDE_L]        = {"L", "cərəyan dalğalanması yoxdur: körpü / motor qoşulmayıb, cərəyan sensoru işləmir"},
    [CP_IDE_STATE]    = {"STATE", "başlamaq olmur: oynaq aktivdir və ya xəta var"},
    [CP_IDE_MOVED]    = {"MOVED", "oynaq öz-özünə hərəkət edir və ya yol həddini keçdi: qravitasiyasız pozaya gətirin, "
                                  "çıxış encoderi yoxdursa gear-i yoxlayın"},
};

static const char *ident_err(unsigned e, bool hint)
{
    if (e >= sizeof IDENT_ERR / sizeof IDENT_ERR[0]) {
        return "naməlum";
    }
    return hint ? IDENT_ERR[e].hint : IDENT_ERR[e].name;
}

/* ölçülmüş və konfiqurasiyadakı dəyər, nisbi fərq ilə */
static void ident_row(const char *what, double meas, double cfg, const char *unit, const char *fmt)
{
    char m[48], c[48], mu[64];
    snprintf(m, sizeof m, fmt, meas);
    snprintf(c, sizeof c, fmt, cfg);
    snprintf(mu, sizeof mu, "%s %s", m, unit);
    label(what);
    pad(mu, 20);
    if (cfg != 0.0) {
        printf("konfiq. %s  (%+.1f%%)", c, 100.0 * (meas - cfg) / cfg);
    }
    printf("\n");
}

typedef struct {
    int32_t r, l, kt, j, tc, b, tg, gear, bl, mdir, odir, vd, ioff, fit;
} ident_res_t;

static bool ident_read(uint8_t node, ident_res_t *x)
{
    return read_par(node, CP_PAR_ID_R, &x->r) && read_par(node, CP_PAR_ID_L, &x->l) &&
           read_par(node, CP_PAR_ID_KT, &x->kt) && read_par(node, CP_PAR_ID_J, &x->j) &&
           read_par(node, CP_PAR_ID_TC, &x->tc) && read_par(node, CP_PAR_ID_B, &x->b) &&
           read_par(node, CP_PAR_ID_TG, &x->tg) && read_par(node, CP_PAR_ID_GEAR, &x->gear) &&
           read_par(node, CP_PAR_ID_BACKLASH, &x->bl) && read_par(node, CP_PAR_ID_MOTOR_DIR, &x->mdir) &&
           read_par(node, CP_PAR_ID_OUT_DIR, &x->odir) && read_par(node, CP_PAR_ID_VD, &x->vd) &&
           read_par(node, CP_PAR_ID_IOFF, &x->ioff) && read_par(node, CP_PAR_ID_FIT, &x->fit);
}

/* nəticələri konfiqurasiyaya yaz. Reduksiya nominala 1%-dən yaxındırsa saxlanılır: pasport dəyəri dəqiqdir
 * (planetar reduktorlarda kəsr: 3249/49), ölçmə ±0.2%-dir və yalnız mühərrik encoderi ilə işləyən oynaqda
 * bu fərq mövqe xətasına çevrilərdi. */
static int ident_apply(uint8_t node, const ident_res_t *x, int32_t gear_cfg, int32_t jm_cfg)
{
    int  rc = 0;
#define W(id, v) (rc |= write_par(node, par_by_id(id), (v), true))
    W(CP_PAR_R, x->r);
    W(CP_PAR_L, x->l);
    W(CP_PAR_KT, x->kt);

    int32_t gear = gear_cfg;
    if (x->gear > 0 && fabs((double)x->gear - gear_cfg) > 0.01 * gear_cfg) {
        gear = x->gear;
        W(CP_PAR_GEAR, gear);
        printf("  DİQQƏT: reduksiya nominaldan %.1f%% fərqlənir — pasportdakı dəqiq nisbəti yazın (set %u gear ...)\n",
               100.0 * (x->gear - gear_cfg) / gear_cfg, node);
    }

    /* J_ölçülmüş = J_motor + J_load / N²: rotorun pasport dəyəri saxlanılır, qalanı yükə */
    const double n2 = (gear * 1e-3) * (gear * 1e-3);
    if (x->j > jm_cfg) {
        const double jl = fmin((double)(x->j - jm_cfg) * n2, (double)INT32_MAX);
        W(CP_PAR_J_LOAD, (int32_t)lround(jl));
    } else {
        printf("  J_ölçülmüş < j_motor: j_motor = J, j_load = 0 (rotorun pasport ətaləti şişirdilib?)\n");
        W(CP_PAR_J_MOTOR, x->j);
        W(CP_PAR_J_LOAD, 0);
    }

    if (x->mdir != 0) {
        W(CP_PAR_MOTOR_DIR, x->mdir);
    }
    if (x->odir != 0) {
        int32_t od = 0;
        if (read_par(node, CP_PAR_OUT_DIR, &od) && od != x->odir) {
            printf("  out_dir dəyişir: out_zero-nu yenidən təyin edin (set %u out_zero here, sıfır pozada)\n", node);
        }
        W(CP_PAR_OUT_DIR, x->odir);
    }

    if (x->bl >= 5 && x->bl <= 1000) {
        W(CP_PAR_BACKLASH, x->bl);
    } else if (x->bl > 1000) {
        printf("  boşluq %.2f° > 10°: yazılmadı — reduktoru / muftanı yoxlayın\n", x->bl * 0.01);
        rc = 1;
    } else if (x->bl >= 0) {
        printf("  boşluq görünmədi (< 0.05°): backlash dəyişmədi\n");
    }
    /* kompensasiya aktivdirsə: öyrənilən sürtünmə cərəyanının başlanğıcı (Tc / Kt) */
    int32_t f = 0;
    if (x->kt > 0 && read_par(node, CP_PAR_BL_FRIC, &f)) {
        W(CP_PAR_BL_FRIC, (int32_t)lround(1e3 * x->tc / x->kt));
    }
#undef W
    return rc;
}

static int cmd_ident(uint8_t node, int argc, char **argv)
{
    double volt = -1.0, travel = -1.0;
    bool   apply = false, save = false, yes = false;
    for (int k = 0; k < argc; k++) {
        char *end = NULL;
        if (strcmp(argv[k], "--apply") == 0) {
            apply = true;
        } else if (strcmp(argv[k], "--save") == 0) {
            save = true;
        } else if (strcmp(argv[k], "--yes") == 0 || strcmp(argv[k], "-y") == 0) {
            yes = true;
        } else if (strcmp(argv[k], "--volt") == 0 && k + 1 < argc) {
            volt = strtod(argv[++k], &end);
            if (*end != '\0' || !(volt >= 0.0 && volt <= 60.0)) {
                fprintf(stderr, "--volt 0..60 V (0 = avto)\n");
                return 2;
            }
        } else if (strcmp(argv[k], "--travel") == 0 && k + 1 < argc) {
            travel = strtod(argv[++k], &end);
            if (*end != '\0' || !(travel >= 1.0 && travel <= 180.0)) {
                fprintf(stderr, "--travel 1..180°\n");
                return 2;
            }
        } else {
            fprintf(stderr, "istifadə: ident N [--volt V] [--travel DƏRƏCƏ] [--apply [--save]] [--yes]\n");
            return 2;
        }
    }
    if (save && !apply) {
        fprintf(stderr, "--save yalnız --apply ilə (ölçmə özü konfiqurasiyanı dəyişmir)\n");
        return 2;
    }

    cp_info_t inf;
    if (!get_info(node, &inf, 500)) {
        fprintf(stderr, "node %u cavab vermir\n", node);
        return 1;
    }
    if (inf.dev_type != CP_DEV_DC) {
        printf("node %u: %s — identifikasiya yalnız DC oynaqlarda var\n", node, dev_str(inf.dev_type));
        return 1;
    }
    if (inf.state & CP_ST_ENABLED) {
        printf("node %u aktivdir: əvvəl disable %u\n", node, node);
        return 1;
    }
    if (inf.fault) {
        printf("node %u-də xəta var (info %u), əvvəl clear %u\n", node, node, node);
        return 1;
    }
    if (volt >= 0.0 && write_par(node, par_by_id(CP_PAR_ID_VOLT), (int32_t)lround(volt * 1e3), false) != 0) {
        return 1;
    }
    if (travel > 0.0 && write_par(node, par_by_id(CP_PAR_ID_TRAVEL), (int32_t)lround(travel * 1e2), false) != 0) {
        return 1;
    }

    /* müqayisə üçün indiki konfiqurasiya */
    int32_t c_r = 0, c_l = 0, c_kt = 0, c_jm = 0, c_jl = 0, c_gear = 0, c_md = 0, c_od = 0, c_bl = 0, v_id = 0,
            t_id = 0, st = 0;
    if (!(read_par(node, CP_PAR_R, &c_r) && read_par(node, CP_PAR_L, &c_l) && read_par(node, CP_PAR_KT, &c_kt) &&
          read_par(node, CP_PAR_J_MOTOR, &c_jm) && read_par(node, CP_PAR_J_LOAD, &c_jl) &&
          read_par(node, CP_PAR_GEAR, &c_gear) && read_par(node, CP_PAR_MOTOR_DIR, &c_md) &&
          read_par(node, CP_PAR_OUT_DIR, &c_od) && read_par(node, CP_PAR_BACKLASH, &c_bl) &&
          read_par(node, CP_PAR_ID_VOLT, &v_id) && read_par(node, CP_PAR_ID_TRAVEL, &t_id) &&
          read_par(node, CP_PAR_ID_STATE, &st))) {
        fprintf(stderr, "node %u: parametrlər oxunmadı (köhnə firmware? ident yoxdur)\n", node);
        return 1;
    }
    if ((st & 0xFF) == CP_ID_RUNNING) {
        printf("node %u-də identifikasiya artıq gedir\n", node);
        return 1;
    }

    char vs[32] = "avto";
    if (v_id > 0) {
        snprintf(vs, sizeof vs, "%.2f V", v_id * 1e-3);
    }
    printf("node %u: identifikasiya. Oynaq başlanğıc mövqedən ±%.1f° hərəkət edəcək (motor tərəfi ±%.0f°), "
           "test gərginliyi %s, ~2 s.\n",
           node, t_id * 0.01, t_id * 0.01 * c_gear * 1e-3, vs);
    printf("  Oynaq qravitasiyasız pozada olmalıdır (ox şaquli və ya qol dayaqda); yol boyunca maneə olmasın.\n"
           "  Tormoz varsa açılır, sonda yenidən bağlanır. Dayandırmaq: Ctrl+C (DISABLE göndərilir).\n");
    if (!yes && isatty(STDIN_FILENO)) {
        printf("Davam edilsin? [y/N] ");
        fflush(stdout);
        char ans[16] = "";
        if (fgets(ans, sizeof ans, stdin) == NULL || (ans[0] != 'y' && ans[0] != 'Y')) {
            printf("ləğv edildi\n");
            return 1;
        }
    }

    struct sigaction sa = {0};
    sa.sa_handler       = on_signal; /* SA_RESTART yoxdur: gözləmə dərhal kəsilir */
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    /* IDENT təkrarı node-da ERR_STATE verir (artıq gedir): ACK itibsə vəziyyətə baxılır */
    int r = command(node, CP_CMD_IDENT, 0, 900, 300);
    if (r == CP_ERR_STATE && read_par(node, CP_PAR_ID_STATE, &st) && (st & 0xFF) == CP_ID_RUNNING) {
        r = CP_OK;
    }
    if (r != CP_OK) {
        printf("ident: %s\n", result_str(r));
        return 1;
    }

    const bool    tty  = isatty(STDOUT_FILENO);
    const int64_t t0   = now_ms();
    int           miss = 0, last = -1;
    const char   *why  = NULL;
    for (;;) {
        if (g_stop) {
            why = "Ctrl+C";
            break;
        }
        if (now_ms() - t0 > 20000) {
            why = "20 s ərzində bitmədi";
            break;
        }
        if (!read_par(node, CP_PAR_ID_STATE, &st)) {
            if (++miss >= 10) {
                why = "node cavab vermir";
                break;
            }
            continue;
        }
        miss = 0;
        const unsigned s = (unsigned)st & 0xFFu, pr = (unsigned)st >> 16 & 0xFFu;
        if (s != CP_ID_RUNNING) {
            break;
        }
        if (tty && (int)pr != last) {
            printf("\r  irəliləyiş %3u%%", pr);
            fflush(stdout);
            last = (int)pr;
        }
        usleep(100000);
    }
    if (tty && last >= 0) {
        printf("\n");
    }
    signal(SIGINT, SIG_DFL);
    signal(SIGTERM, SIG_DFL);
    if (why != NULL) {
        const int d = command(node, CP_CMD_DISABLE, 0, 500, 100);
        printf("ident dayandırıldı: %s; disable: %s\n", why, result_str(d));
        return 1;
    }

    const unsigned s = (unsigned)st & 0xFFu, e = (unsigned)st >> 8 & 0xFFu;
    if (s != CP_ID_DONE) {
        printf("ident: UĞURSUZ — %s\n  %s\n", ident_err(e, false), ident_err(e, true));
        return 1;
    }
    ident_res_t x;
    if (!ident_read(node, &x)) {
        printf("ident: nəticələr oxunmadı\n");
        return 1;
    }

    const double N  = (x.gear > 0 ? x.gear : c_gear) * 1e-3;
    const double jc = (c_jm + c_jl / (c_gear * 1e-3 * c_gear * 1e-3)) * 1e-9;
    printf("ident: OK (%.1f s). Nəticələr motor valında:\n", (now_ms() - t0) * 1e-3);
    ident_row("R", x.r * 1e-3, c_r * 1e-3, "Ω", "%.3f");
    ident_row("L", x.l * 1e-3, c_l * 1e-3, "mH", "%.3f");
    ident_row("Kt = Ke", x.kt * 1e-6, c_kt * 1e-6, "Nm/A", "%.4f");
    ident_row("J", x.j * 1e-9, jc, "kg·m²", "%.3e");
    printf("                                     (konfiq. J = j_motor + j_load / gear²)\n");
    if (x.gear > 0) {
        ident_row("reduksiya", x.gear * 1e-3, c_gear * 1e-3, "", "%.2f");
    } else {
        label("reduksiya");
        printf("ölçülmədi (çıxış encoderi yoxdur), konfiq. %.3f\n", c_gear * 1e-3);
    }
    label("boşluq");
    if (x.bl < 0) {
        printf("ölçülmədi (çıxış encoderi yoxdur)\n");
    } else {
        printf("%.2f° çıxışda (boşluq + elastik burulma), konfiq. %.2f°\n", x.bl * 0.01, c_bl * 0.01);
    }
    label("motor_dir");
    printf("%+d%s\n", (int)x.mdir, x.mdir == c_md ? "" : "  ← konfiqurasiyada səhvdir");
    label("out_dir");
    if (x.odir == 0) {
        printf("ölçülmədi\n");
    } else {
        printf("%+d%s\n", (int)x.odir, x.odir == c_od ? "" : "  ← konfiqurasiyada səhvdir");
    }
    label("sürtünmə Tc");
    printf("%.4f Nm (%.3f A; çıxışda %.3f Nm)\n", x.tc * 1e-6, x.kt > 0 ? (double)x.tc / x.kt : 0.0,
           x.tc * 1e-6 * N);
    label("özlü b");
    printf("%.3g Nm·s/rad\n", x.b * 1e-9);
    label("sabit yük Tg");
    printf("%.4f Nm (çıxışda %.3f Nm)%s\n", x.tg * 1e-6, x.tg * 1e-6 * N,
           (x.kt > 0 && fabs((double)x.tg) > 0.5 * x.tc) ? "  ← qravitasiya: boşluq tam görünməyə bilər" : "");
    label("ölü vaxt Vd");
    printf("%.3f V (körpü + fırça)\n", x.vd * 1e-3);
    label("I ofseti");
    printf("%d mA\n", (int)x.ioff);
    label("model qalığı");
    printf("%.3f V rms\n", x.fit * 1e-3);
    printf("  Qeyd: URDF-in müsbət istiqaməti ölçülə bilməz — move ilə yoxlayın; tərsdirsə motor naqillərini\n"
           "  (M+/M−) dəyişib identifikasiyanı təkrarlayın.\n");

    if (!apply) {
        printf("(konfiqurasiyaya yazmaq üçün: ident %u --apply [--save])\n", node);
        return 0;
    }
    printf("yazılır:\n");
    int rc = ident_apply(node, &x, c_gear, c_jm);
    if (rc == 0 && save) {
        rc = simple_cmd(node, CP_CMD_SAVE, 0, "save", 3000, 500);
    } else if (rc == 0) {
        printf("(flash-a yazmaq üçün: save %u)\n", node);
    }
    return rc;
}

static void usage(const char *a0)
{
    fprintf(stderr,
            "istifadə: %s [-i udp|vcan0|can0] [-r] KOMANDA\n"
            "  scan | info N | dump N | get N PAR.. | set N PAR DƏYƏR.. | save N | reboot N | reset-params N\n"
            "  set-id N YENİ | backup N FAYL | restore N FAYL | enable N | disable N | clear N | stop N\n"
            "  move N DƏRƏCƏ | monitor N [SANİYƏ] | estop [hold|off] | params\n"
            "  ident N [--volt V] [--travel DƏRƏCƏ] [--apply [--save]] [--yes]\n",
            a0);
}

int main(int argc, char **argv)
{
    const char *ifname = "udp";
    int         opt;
    while ((opt = getopt(argc, argv, "+i:rh")) != -1) {
        switch (opt) {
        case 'i': ifname = optarg; break;
        case 'r': RAW = 1; break;
        default: usage(argv[0]); return opt == 'h' ? 0 : 2;
        }
    }
    if (optind >= argc) {
        usage(argv[0]);
        return 2;
    }
    const char *cmd  = argv[optind];
    char      **args = &argv[optind + 1];
    const int   na   = argc - optind - 1;

    if (strcmp(cmd, "params") == 0) { /* bus lazım deyil */
        for (size_t k = 0; k < N_PARS; k++) {
            printf("0x%02X %-12s ", PARS[k].id, PARS[k].name);
            pad(PARS[k].unit, 7);
            printf(" %s%s\n", PARS[k].help, (PARS[k].flags & P_RO) ? " [yalnız oxu]" : "");
        }
        return 0;
    }

    char err[160];
    CI = canif_open(ifname, err, sizeof err);
    if (CI == NULL) {
        fprintf(stderr, "node_tool: CAN interfeysi açılmadı: %s (%s)\n", ifname, err);
        return 1;
    }
    int       rc   = 2;
    const int node = (na >= 1 && strcmp(cmd, "scan") != 0 && strcmp(cmd, "estop") != 0) ? parse_node(args[0]) : -1;
    if (strcmp(cmd, "scan") == 0) {
        rc = cmd_scan();
    } else if (strcmp(cmd, "estop") == 0) {
        cp_frame_t f;
        const bool off = na > 0 && strcmp(args[0], "off") == 0;
        cp_enc_estop(&f, off ? CP_ESTOP_OFF : CP_ESTOP_HOLD);
        send(&f);
        printf("ESTOP %s göndərildi\n", off ? "OFF" : "HOLD");
        rc = 0;
    } else if (node < 0) {
        usage(argv[0]);
    } else {
        const uint8_t n = (uint8_t)node;
        if (strcmp(cmd, "info") == 0) {
            rc = cmd_info(n);
        } else if (strcmp(cmd, "dump") == 0) {
            rc = cmd_dump(n);
        } else if (strcmp(cmd, "get") == 0 && na >= 2) {
            rc = cmd_get(n, na - 1, args + 1);
        } else if (strcmp(cmd, "set") == 0) {
            rc = cmd_set(n, na - 1, args + 1);
        } else if (strcmp(cmd, "save") == 0) {
            rc = simple_cmd(n, CP_CMD_SAVE, 0, "save", 3000, 500);
        } else if (strcmp(cmd, "reset-params") == 0) {
            rc = simple_cmd(n, CP_CMD_RESET_PARAMS, 0, "reset-params", 3000, 500);
            if (rc == 0) {
                printf("(qüvvəyə minməsi üçün: reboot %u — node lövhənin default ID-si ilə qalxacaq)\n", n);
            }
        } else if (strcmp(cmd, "reboot") == 0) {
            rc = do_reboot(n, n);
        } else if (strcmp(cmd, "set-id") == 0 && na == 2) {
            const int nid = parse_node(args[1]);
            rc            = nid < 0 ? 2 : cmd_set_id(n, (uint8_t)nid);
        } else if (strcmp(cmd, "backup") == 0 && na == 2) {
            rc = cmd_backup(n, args[1]);
        } else if (strcmp(cmd, "restore") == 0 && na == 2) {
            rc = cmd_restore(n, args[1]);
        } else if (strcmp(cmd, "enable") == 0) {
            rc = simple_cmd(n, CP_CMD_ENABLE, 0, "enable", 2500, 100);
        } else if (strcmp(cmd, "disable") == 0) {
            rc = simple_cmd(n, CP_CMD_DISABLE, 0, "disable", 500, 100);
        } else if (strcmp(cmd, "clear") == 0) {
            rc = simple_cmd(n, CP_CMD_CLEAR_FAULT, 0, "clear", 500, 100);
        } else if (strcmp(cmd, "stop") == 0) {
            rc = simple_cmd(n, CP_CMD_QUICK_STOP, 0, "stop", 500, 100);
        } else if (strcmp(cmd, "move") == 0 && na == 2) {
            char        *end;
            const double deg = strtod(args[1], &end);
            if (*end != '\0' || !isfinite(deg)) {
                usage(argv[0]);
            } else {
                rc = simple_cmd(n, CP_CMD_MOVE_TO, (int32_t)lround(deg * 100.0), "move", 500, 100);
            }
        } else if (strcmp(cmd, "monitor") == 0) {
            rc = cmd_monitor(n, na >= 2 ? atof(args[1]) : 1e9);
        } else if (strcmp(cmd, "ident") == 0) {
            rc = cmd_ident(n, na - 1, args + 1);
        } else {
            usage(argv[0]);
        }
    }
    canif_close(CI);
    return rc;
}
