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
};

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
