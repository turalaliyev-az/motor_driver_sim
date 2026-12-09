/*
 * canproto — robot oynaqları üçün kompakt CAN protokolu.
 * CAN 2.0A (11-bit ID), 1 Mbit/s. Tam təsvir: docs/PROTOCOL.md
 *
 * Bu fayl yalnız çərçivələri kodlayır və açır: vəziyyət saxlamır, hardware-dən
 * asılı deyil. Master (ESP32-S3) və node-lar (STM32) eyni faylı istifadə edir.
 *
 * Vahidlər (motor növündən asılı deyil — DC, stepper, ...):
 *   mövqe   : 0.01° (centidegree, "cdeg"), çıxış valı üzrə
 *   sürət   : 0.01°/s
 *   cərəyan : mA
 * Çoxbaytlı sahələr little-endian.
 */
#ifndef CANPROTO_H
#define CANPROTO_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CP_PROTO_VERSION 1u

typedef struct {
    uint16_t id;  /* 11-bit */
    uint8_t  len; /* 0..8   */
    uint8_t  data[8];
} cp_frame_t;

/* ---- ID = (funksiya << 7) | node.  Kiçik ID = yüksək prioritet. ---- */
#define CP_FUNC_ESTOP  0u /* 0x000        master -> hamı                 */
#define CP_FUNC_STREAM 1u /* 0x080 + qrup master -> hamı (3 oynaq/çərçivə)*/
#define CP_FUNC_STATUS 2u /* 0x100 + node node -> master                 */
#define CP_FUNC_CMD    3u /* 0x180 + node master -> node                 */
#define CP_FUNC_ACK    4u /* 0x200 + node node -> master                 */
#define CP_FUNC_PREQ   5u /* 0x280 + node master -> node: parametr       */
#define CP_FUNC_PRESP  6u /* 0x300 + node node -> master                 */
#define CP_FUNC_INFO   7u /* 0x380 + node node -> master: 1 Hz + açılışda*/

#define CP_ID(func, node) ((uint16_t)((((unsigned)(func)) << 7) | (((unsigned)(node)) & 0x7Fu)))
#define CP_ID_FUNC(id)    ((uint8_t)(((unsigned)(id) >> 7) & 0x0Fu))
#define CP_ID_NODE(id)    ((uint8_t)((unsigned)(id) & 0x7Fu))

#define CP_NODE_MIN     1u
#define CP_NODE_MAX     126u
#define CP_STREAM_SLOTS 3u

/* node 1,2,3 -> qrup 0;  4,5,6 -> qrup 1; ... */
static inline uint8_t cp_stream_group(uint8_t node) { return (uint8_t)((node - 1u) / CP_STREAM_SLOTS); }
static inline uint8_t cp_stream_slot(uint8_t node) { return (uint8_t)((node - 1u) % CP_STREAM_SLOTS); }

/* ESTOP rejimləri */
#define CP_ESTOP_HOLD 0u /* sürətlə dayan və mövqeyi saxla */
#define CP_ESTOP_OFF  1u /* gücü kəs (diqqət: qravitasiya altında oynaq düşə bilər) */

/* CMD əməliyyatları */
enum {
    CP_CMD_ENABLE      = 1, /* arg: mode (hələlik yalnız CP_MODE_POSITION) */
    CP_CMD_DISABLE     = 2,
    CP_CMD_MOVE_TO     = 3, /* arg: int32 mövqe, cdeg — trapezoid profil ilə */
    CP_CMD_QUICK_STOP  = 4,
    CP_CMD_CLEAR_FAULT = 5,
    CP_CMD_REQ_INFO    = 6, /* node INFO göndərir (açılışda itibsə) */
    /* Platforma komandaları (node_sys): yalnız oynaq tam söndürülmüş halda, əks halda CP_ERR_STATE */
    CP_CMD_SAVE         = 7, /* parametrləri flash-a yaz. ACK yazı bitəndə gəlir (adətən <1 ms, sektor
                                silinməsi lazım olsa ~0.5 s — node bu müddətdə "kar"dır). İdempotentdir:
                                dəyişiklik yoxdursa dərhal OK */
    CP_CMD_REBOOT       = 8, /* ACK-dan ~20 ms sonra proqram reset (yeni NODE_ID bundan sonra qüvvəyə minir) */
    CP_CMD_RESET_PARAMS = 9, /* boş qeyd yaz: növbəti açılışda bütün parametrlər default olur */
    CP_CMD_IDENT        = 10, /* DC: motor + reduktor parametrlərinin identifikasiyası (~1.5 s; oynaq
                                 başlanğıcdan ±ID_TRAVEL hərəkət edir, gərginlik rejimində — qravitasiyanı
                                 saxlamır). ACK OK = başladı (tormoz açılır); gedişat və nəticə
                                 CP_PAR_ID_STATE-də. DISABLE / ESTOP dayandırır. Step: UNSUPPORTED */
};
#define CP_MODE_POSITION 3u

/* ACK / PRESP nəticələri */
enum {
    CP_OK              = 0,
    CP_ERR_ARG         = 1,
    CP_ERR_STATE       = 2,
    CP_ERR_FAULT       = 3,
    CP_ERR_UNSUPPORTED = 4,
};

/* Cihaz növləri (INFO) */
enum {
    CP_DEV_DC      = 1, /* fırçalı DC, ikili döngü */
    CP_DEV_STEPPER = 2,
};

/* Vəziyyət bitləri (STATUS.state, INFO.state) */
#define CP_ST_ENABLED   (1u << 0)
#define CP_ST_FAULT     (1u << 1)
#define CP_ST_STREAMING (1u << 2) /* stream-i izləyir                         */
#define CP_ST_TIMEOUT   (1u << 3) /* stream kəsildi -> özü dayandı            */
#define CP_ST_REJECTED  (1u << 4) /* stream hədəfi cari mövqedən çox uzaq idi */
#define CP_ST_MOVING    (1u << 5) /* MOVE_TO / QUICK_STOP icra olunur         */

/* Parametrlər (PREQ/PRESP) */
enum {
    CP_PAR_STATUS_DIV = 0x01, /* STATUS hər N-ci STREAM-ə cavab olaraq (1..16)  */
    CP_PAR_MAX_JUMP   = 0x02, /* cdeg: stream başlayanda icazə verilən fərq    */
    CP_PAR_EXTRAP     = 0x03, /* stream kəsiləndə ekstrapolyasiya periodları (1..20),
                                 sonra TIMEOUT. Default 2 (500 Hz-də 6 ms watchdog) */
    CP_PAR_VEL_MAX    = 0x10, /* cdeg/s  (MOVE_TO üçün)                         */
    CP_PAR_ACC_MAX    = 0x11, /* cdeg/s²                                        */
    CP_PAR_I_MAX      = 0x12, /* mA                                             */
    CP_PAR_POS_MIN    = 0x13, /* cdeg                                           */
    CP_PAR_POS_MAX    = 0x14, /* cdeg                                           */
    CP_PAR_BACKLASH   = 0x15, /* cdeg: reduktor boşluğu (0 = kompensasiya yoxdur);
                                 yazmaq yalnız söndürülmüş oynaqda, oxumaq öyrənilən b̂-ni verir */
    CP_PAR_BL_LEARN   = 0x16, /* ‰: öyrənmə əmsalı 0..1000 (çıxış encoderi lazımdır) */
    /* --- oynaq / encoder (yazmaq yalnız söndürülmüş halda) --- */
    CP_PAR_OUT_ZERO   = 0x17, /* count [0, out_cpr): çıxış encoderinin 0° nöqtəsi; -1 yazmaq = "indiki yer 0°-dir" */
    CP_PAR_OUT_RAW    = 0x18, /* yalnız oxu: çıxış encoderinin xam dəyəri (etibarsızdırsa -1)    */
    CP_PAR_MOTOR_DIR  = 0x19, /* ±1: motor encoderinin (DC) / DIR pininin (step) istiqaməti     */
    CP_PAR_OUT_DIR    = 0x1A, /* ±1: çıxış encoderinin istiqaməti                               */
    CP_PAR_FOLLOW_ERR = 0x1B, /* cdeg: following error həddi                                    */
    CP_PAR_CORR_MAX   = 0x1C, /* cdeg: ikili döngü düzəlişinin həddi                            */
    CP_PAR_ACC_STOP   = 0x1D, /* cdeg/s²: QUICK_STOP / ESTOP HOLD təcili                        */
    CP_PAR_FEEDBACK   = 0x1E, /* 0 = motor/açıq, 1 = çıxış (yalnız DC), 2 = ikili               */
    CP_PAR_BL_FRIC    = 0x1F, /* mA: öyrənilmiş sürtünmə f̂ (boşluq qərarları üçün; saxlanır)     */
    /* --- platforma (node_sys) --- */
    CP_PAR_NODE_ID     = 0x20, /* 1..126; SAVE + REBOOT-dan sonra qüvvəyə minir                  */
    CP_PAR_VBUS        = 0x21, /* yalnız oxu, mV                                                 */
    CP_PAR_TEMP        = 0x22, /* yalnız oxu, 0.1 °C (sensor yoxdursa INT32_MIN)                  */
    CP_PAR_TEMP_MAX    = 0x23, /* 0.1 °C: OVERTEMP həddi                                         */
    CP_PAR_RESET_CAUSE = 0x24, /* yalnız oxu: CP_RST_* bitləri                                   */
    CP_PAR_CRASH_PC    = 0x25, /* yalnız oxu: son HardFault-un PC-si (0 = olmayıb)               */
    CP_PAR_SYS_FLAGS   = 0x26, /* yalnız oxu: CP_SYS_* bitləri                                   */
    CP_PAR_FW_VERSION  = 0x27, /* yalnız oxu: (major << 16) | (minor << 8) | patch                */
    CP_PAR_ISR_LOAD    = 0x28, /* yalnız oxu: ISR-in maks. yükü ‰ | (növbəti triggerə çatmama sayı << 16) */
    CP_PAR_CAN_ERR     = 0x29, /* yalnız oxu: TEC | REC << 8 | bus-off sayı << 16                 */
    CP_PAR_RX_DROP     = 0x2A, /* yalnız oxu: itən çərçivələr (RX FIFO + proqram növbəsi + TX)    */
    CP_PAR_STACK_FREE  = 0x2B, /* yalnız oxu: stekin heç vaxt toxunulmamış hissəsi, bayt          */
    CP_PAR_ENC_ERR     = 0x2C, /* yalnız oxu: çıxış encoderinin xəta sayı (paritet, EF, SPI)      */
    CP_PAR_BRAKE_REL   = 0x2D, /* ms: tormoz açılandan sonra "enabled" olmağa qədər (0 = tormoz yoxdur) */
    CP_PAR_BRAKE_ENG   = 0x2E, /* ms: tormoz bağlanandan sonra motorun söndürülməsinə qədər      */
    CP_PAR_UPTIME      = 0x2F, /* yalnız oxu, s                                                  */
    /* --- motor modeli (yazmaq yalnız söndürülmüş halda; gainlər avtomatik yenidən hesablanır) --- */
    CP_PAR_GEAR       = 0x30, /* ‰: reduksiya × 1000                                            */
    CP_PAR_MOTOR_CPR  = 0x31, /* DC: motor encoderi count/dövr (4x); step: tam addım/dövr       */
    CP_PAR_MICROSTEPS = 0x32, /* step: 1..256 (2-nin qüvvəti)                                    */
    CP_PAR_R          = 0x33, /* mΩ                                                              */
    CP_PAR_L          = 0x34, /* µH                                                              */
    CP_PAR_KT         = 0x35, /* µNm/A                                                           */
    CP_PAR_J_MOTOR    = 0x36, /* g·mm² (1e-9 kg·m²)                                              */
    CP_PAR_J_LOAD     = 0x37, /* g·mm², çıxış valı üzrə (maks. ~2.1 kg·m²)                       */
    CP_PAR_I_TRIP     = 0x38, /* mA: ani cərəyan qoruması                                       */
    CP_PAR_VBUS_MIN   = 0x39, /* mV                                                              */
    CP_PAR_VBUS_MAX   = 0x3A, /* mV (0 = yoxlama yoxdur)                                         */
    CP_PAR_BW_CUR     = 0x3B, /* mHz: cərəyan döngüsü                                            */
    CP_PAR_BW_VEL     = 0x3C, /* mHz: sürət döngüsü                                              */
    CP_PAR_BW_POS     = 0x3D, /* mHz: mövqe döngüsü                                              */
    CP_PAR_BW_CORR    = 0x3E, /* mHz: ikili döngü düzəlişi                                       */
    CP_PAR_BW_OBS     = 0x3F, /* mHz: sürət müşahidəçisi                                         */
    CP_PAR_DUTY_MAX   = 0x40, /* ‰                                                               */
    CP_PAR_BL_KEEP    = 0x41, /* mA: öyrənilmiş "saxla" həddi (0 = hələ yoxdur; saxlanır)        */

    /* identifikasiya (CP_CMD_IDENT, yalnız DC). Nəticələr motor valında, son icranın; VOLT və TRAVEL
     * xaricində yalnız oxu. Yazılmır və saxlanmır: master yoxlayıb adi parametrlərə (R, L, KT ...) yazır. */
    CP_PAR_ID_STATE     = 0x50, /* CP_ID_* | (CP_IDE_* << 8) | (irəliləyiş % << 16)                   */
    CP_PAR_ID_VOLT      = 0x51, /* mV: test gərginliyi, 0 = avto: min(Vbus/4, 6 V)                     */
    CP_PAR_ID_TRAVEL    = 0x52, /* cdeg: çıxışın başlanğıcdan hər tərəfə yolu (default 1500)           */
    CP_PAR_ID_R         = 0x53, /* mΩ                                                                  */
    CP_PAR_ID_L         = 0x54, /* µH                                                                  */
    CP_PAR_ID_KT        = 0x55, /* µNm/A                                                               */
    CP_PAR_ID_J         = 0x56, /* g·mm²: tam ətalət motor valında, J_motor + J_load/N²                */
    CP_PAR_ID_TC        = 0x57, /* µNm: Coulomb sürtünməsi                                             */
    CP_PAR_ID_B         = 0x58, /* nNm·s/rad: özlü sürtünmə                                            */
    CP_PAR_ID_TG        = 0x59, /* µNm: sabit yük (qravitasiya), işarəli                               */
    CP_PAR_ID_GEAR      = 0x5A, /* ‰: ölçülmüş reduksiya (0 = çıxış encoderi yoxdur)                   */
    CP_PAR_ID_BACKLASH  = 0x5B, /* cdeg: itirilmiş hərəkət (boşluq + elastik burulma); -1 = ölçülmədi  */
    CP_PAR_ID_MOTOR_DIR = 0x5C, /* ±1: MOTOR_DIR-in düzgün dəyəri                                      */
    CP_PAR_ID_OUT_DIR   = 0x5D, /* ±1: OUT_DIR-in düzgün dəyəri, 0 = ölçülmədi                          */
    CP_PAR_ID_VD        = 0x5E, /* mV: körpünün ölü vaxtı + fırça düşküsü                              */
    CP_PAR_ID_IOFF      = 0x5F, /* mA: cərəyan sensorunun qalıq ofseti (0 V-da)                         */
    CP_PAR_ID_FIT       = 0x60, /* mV: elektrik modelinin rms qalığı                                   */
};

/* CP_PAR_ID_STATE: vəziyyət (bayt 0) və xəta (bayt 1) — firmware/mc_ident.h ilə eyni */
enum { CP_ID_IDLE = 0, CP_ID_RUNNING = 1, CP_ID_DONE = 2, CP_ID_FAILED = 3 };
enum {
    CP_IDE_OK       = 0,
    CP_IDE_ABORT    = 1, /* DISABLE / ESTOP / xəta ilə dayandırıldı                               */
    CP_IDE_CURRENT  = 2, /* cərəyan həddində qaldı, rotor fırlanmır: tormoz bağlı, mexanika ilişib */
    CP_IDE_NOMOTION = 3, /* motor encoderi hərəkət görmür: encoder kabeli, tormoz                  */
    CP_IDE_STEADY   = 4, /* sabit sürətə çatmadı: yol həddi kiçikdir / yük çox ağırdır             */
    CP_IDE_ISENSE   = 5, /* cərəyan gərginliyin əksinə dəyişir: sensorun polaritəsi tərsdir        */
    CP_IDE_FIT      = 6, /* model uyğun gəlmir: ölçmələr ziddiyyətlidir (səs-küy, sürüşmə)         */
    CP_IDE_L        = 7, /* L ölçülmədi (cərəyan dalğalanması yoxdur: körpü / motor qoşulmayıb)     */
    CP_IDE_STATE    = 8, /* başlamaq olmur: oynaq aktivdir və ya xəta var                          */
    CP_IDE_MOVED    = 9, /* oynaq öz-özünə hərəkət edir (qravitasiya): qravitasiyasız pozada edin   */
};

/* CP_PAR_RESET_CAUSE bitləri */
#define CP_RST_POWER    (1u << 0) /* qida açıldı (POR/PDR)                    */
#define CP_RST_PIN      (1u << 1) /* NRST pini                                */
#define CP_RST_BROWNOUT (1u << 2) /* BOR: qida gərginliyi düşdü               */
#define CP_RST_SOFTWARE (1u << 3) /* REBOOT komandası                         */
#define CP_RST_WATCHDOG (1u << 4) /* IWDG: ISR və ya əsas döngü dondu         */
#define CP_RST_CRASH    (1u << 5) /* HardFault/NMI: CRASH_PC-yə baxın         */
#define CP_RST_LOWPOWER (1u << 6)
#define CP_RST_WWDG     (1u << 7)

/* CP_PAR_SYS_FLAGS bitləri */
#define CP_SYS_PARAMS_LOADED (1u << 0) /* flash-dan etibarlı qeyd yükləndi                  */
#define CP_SYS_PARAMS_REJECT (1u << 1) /* qeyddəki bəzi parametrlər qəbul edilmədi          */
#define CP_SYS_STORE_ERR     (1u << 2) /* flash yazma/silmə xətası                          */
#define CP_SYS_HSE_FAIL      (1u << 3) /* kvars işə düşmədi: HSI ilə işləyir, ENABLE bloklanır */
#define CP_SYS_CAN_SELFTEST  (1u << 4) /* CAN loopback özünü yoxlama keçmədi               */
#define CP_SYS_ISENSE_FAIL   (1u << 5) /* cərəyan sensorunun sıfırı diapazondan kənardır  */
#define CP_SYS_DRV_COMM      (1u << 6) /* sürücü çipi ilə əlaqə yoxdur (TMC2209 UART)       */
#define CP_SYS_NOT_READY     (1u << 7) /* aparat hələ hazır deyil (kalibrləmə gedir)        */
#define CP_SYS_SAVE_BUSY     (1u << 8) /* SAVE / RESET_PARAMS icra olunur                   */
#define CP_SYS_TEMP_SENSOR   (1u << 9) /* NTC qırıq/qısa qapanıb (OVERTEMP kimi işlənir)   */

/* ---- Mesajlar ---- */
typedef struct {
    int16_t pos[CP_STREAM_SLOTS]; /* cdeg, 16-bitə sarılmış (cp_wrap16) */
    uint8_t seq;                  /* hər çərçivədə +1                   */
    uint8_t period;               /* stream periodu, 0.1 ms vahidində   */
} cp_stream_t;

typedef struct {
    int16_t pos;        /* cdeg, sarılmış                     */
    int16_t current_ma;
    uint8_t seq;        /* qəbul edilən son STREAM seq        */
    uint8_t state;      /* CP_ST_*                            */
    uint8_t fault;      /* cihaza aid xəta kodu, 0 = yoxdur   */
} cp_status_t;

typedef struct {
    uint8_t op;
    uint8_t mode;  /* ENABLE         */
    int32_t pos;   /* MOVE_TO, cdeg  */
} cp_cmd_t;

typedef struct {
    uint8_t op;
    uint8_t result;
} cp_ack_t;

typedef struct {
    bool    write;
    uint8_t param;
    int32_t value;
} cp_preq_t;

typedef struct {
    uint8_t param;
    uint8_t result;
    int32_t value; /* əməliyyatdan sonrakı faktiki dəyər */
} cp_presp_t;

typedef struct {
    uint8_t dev_type;
    uint8_t proto_ver;
    uint8_t state;
    uint8_t fault;
    int32_t pos; /* cdeg, TAM (sarılmamış) — master bununla başlayır */
} cp_info_t;

/* ---- 16-bit sarılma ----
 * Göndərən 32-bit mövqenin aşağı 16 bitini yollayır. Qəbul edən onu öz
 * istinad nöqtəsinə ən yaxın dəyərə "açır". Şərt: iki ardıcıl dəyər arasındakı
 * fərq ±327.67°-dən kiçik olsun (500 Hz-də bu, 160 000 °/s deməkdir). */
static inline int16_t cp_wrap16(int32_t v)
{
    return (int16_t)(uint16_t)(uint32_t)v;
}
static inline int32_t cp_unwrap16(int32_t ref, int16_t w)
{
    const uint16_t d = (uint16_t)((uint16_t)w - (uint16_t)(uint32_t)ref);
    return ref + (int32_t)(int16_t)d;
}

/* ---- Kodlama ---- */
void cp_enc_estop(cp_frame_t *f, uint8_t mode);
void cp_enc_stream(cp_frame_t *f, uint8_t group, const cp_stream_t *s);
void cp_enc_status(cp_frame_t *f, uint8_t node, const cp_status_t *s);
void cp_enc_cmd(cp_frame_t *f, uint8_t node, const cp_cmd_t *c);
void cp_enc_ack(cp_frame_t *f, uint8_t node, const cp_ack_t *a);
void cp_enc_preq(cp_frame_t *f, uint8_t node, const cp_preq_t *p);
void cp_enc_presp(cp_frame_t *f, uint8_t node, const cp_presp_t *p);
void cp_enc_info(cp_frame_t *f, uint8_t node, const cp_info_t *i);

/* ---- Açma: uzunluq və ya funksiya uyğun gəlməsə false ---- */
bool cp_dec_estop(const cp_frame_t *f, uint8_t *mode);
bool cp_dec_stream(const cp_frame_t *f, cp_stream_t *s);
bool cp_dec_status(const cp_frame_t *f, cp_status_t *s);
bool cp_dec_cmd(const cp_frame_t *f, cp_cmd_t *c);
bool cp_dec_ack(const cp_frame_t *f, cp_ack_t *a);
bool cp_dec_preq(const cp_frame_t *f, cp_preq_t *p);
bool cp_dec_presp(const cp_frame_t *f, cp_presp_t *p);
bool cp_dec_info(const cp_frame_t *f, cp_info_t *i);

/* Vahid çevirmələri (float radian <-> cdeg) */
int32_t cp_rad_to_cdeg(float rad);
float   cp_cdeg_to_rad(int32_t cdeg);

#ifdef __cplusplus
}
#endif

#endif /* CANPROTO_H */
