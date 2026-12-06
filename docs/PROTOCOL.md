# Robot oynaqları üçün CAN protokolu (v1)

CAN 2.0A (11-bit ID), 1 Mbit/s. Bir master (ESP32-S3) və 126-ya qədər node (STM32 sürücülər).
Motor növündən asılı deyil: DC və step motorlar eyni mesajlarla idarə olunur.

Kod: `firmware/can/canproto.{h,c}` (kodlama), `can_node.{h,c}` (sürücü tərəfi),
`can_master.{h,c}` (master tərəfi). Testlər: `make test`. Bütün sistemin simulyasiyası: `make bus`.

## Vahidlər

| Kəmiyyət | Vahid | Tip |
|---|---|---|
| Mövqe | 0.01° (cdeg), çıxış valı üzrə | int32, stream-də int16 (sarılmış) |
| Sürət | 0.01°/s | int32 |
| Cərəyan | mA | int16 |

Bütün çoxbaytlı sahələr little-endian formatındadır.

## ID sxemi

`ID = (funksiya << 7) | node`. Kiçik ID arbitrajda qalib gəlir, ona görə funksiyalar vaciblik sırasına görə düzülüb.

| Funksiya | ID | İstiqamət | Uzunluq | Təyinat |
|---|---|---|---|---|
| 0 ESTOP | `0x000` | master → hamı | 1 | təcili dayanma |
| 1 STREAM | `0x080 + qrup` | master → hamı | 8 | 3 oynağın mövqe hədəfi |
| 2 STATUS | `0x100 + node` | node → master | 7 | STREAM-ə cavab |
| 3 CMD | `0x180 + node` | master → node | 1–5 | komanda |
| 4 ACK | `0x200 + node` | node → master | 2 | komandanın nəticəsi |
| 5 PREQ | `0x280 + node` | master → node | 2 / 6 | parametr oxu/yaz |
| 6 PRESP | `0x300 + node` | node → master | 6 | parametr cavabı |
| 7 INFO | `0x380 + node` | node → master | 8 | açılışda və hər 1 s |

## Mesajlar

**STREAM** (`0x080 + g`): node `3g+1`, `3g+2`, `3g+3` üçün.

| Bayt | 0–1 | 2–3 | 4–5 | 6 | 7 |
|---|---|---|---|---|---|
| | pos[0] int16 | pos[1] int16 | pos[2] int16 | seq | period (0.1 ms) |

`pos` 32-bit mövqenin aşağı 16 bitidir. Qəbul edən onu öz istinad nöqtəsinə ən yaxın dəyərə açır
(`cp_unwrap16`). Şərt: iki ardıcıl hədəf arasındakı fərq 327.67°-dən kiçik olmalıdır. 500 Hz-də bu, 160 000 °/s deməkdir,
yəni çox dövrlü hərəkət də itkisiz ötürülür.

**STATUS** (`0x100 + n`): `pos` int16 (sarılmış, faktiki mövqe), `current` int16 mA, `seq` (qəbul edilən son
STREAM), `state` (bitlər aşağıda), `fault` (motorun xəta kodu). Node bunu `seq % STATUS_DIV == 0` olan
hər STREAM-dən sonra göndərir.

**INFO** (`0x380 + n`): `dev_type` (1 = DC, 2 = stepper), `proto_ver`, `state`, `fault`, `pos` int32 (**tam**
mövqe). Master ilk tanışlığı və 16-bitlik açmanı bu dəyərlə başlayır.

**CMD** (`0x180 + n`), bayt 0 = əməliyyat:

| Op | Ad | Arqument |
|---|---|---|
| 1 | ENABLE | bayt 1: rejim (3 = mövqe) |
| 2 | DISABLE | — |
| 3 | MOVE_TO | bayt 1–4: int32 mövqe, trapezoid profillə |
| 4 | QUICK_STOP | — |
| 5 | CLEAR_FAULT | — |
| 6 | REQ_INFO | — (node INFO göndərir) |

**ACK**: `op`, `result` (0 OK, 1 səhv arqument, 2 səhv vəziyyət, 3 aktiv xəta, 4 dəstəklənmir).

**PREQ**: `write` (0/1), `param`, [int32 dəyər]. **PRESP**: `param`, `result`, int32 faktiki dəyər.

| Param | Ad | Vahid |
|---|---|---|
| 0x01 | STATUS_DIV | 1–16 |
| 0x02 | MAX_JUMP | cdeg |
| 0x03 | EXTRAP | 1–20 period (default 2): stream kəsiləndə ekstrapolyasiya, sonra TIMEOUT |
| 0x10 | VEL_MAX | cdeg/s |
| 0x11 | ACC_MAX | cdeg/s² |
| 0x12 | I_MAX | mA |
| 0x13 / 0x14 | POS_MIN / POS_MAX | cdeg |
| 0x15 | BACKLASH | cdeg: reduktor boşluğu 0..1000, 0 = kompensasiya yoxdur. Yazmaq yalnız söndürülmüş oynaqda (əks halda PRESP result = 1). Oxumaq öyrənilən b̂-ni qaytarır |
| 0x16 | BL_LEARN | ‰: b̂-nin öyrənmə əmsalı 0..1000 (çıxış encoderi lazımdır; default 700) |

**state** bitləri: 0 ENABLED, 1 FAULT, 2 STREAMING, 3 TIMEOUT, 4 REJECTED, 5 MOVING.

Reduktor boşluğunun kompensasiyası tamamilə node-un içindədir (`firmware/backlash.c`): master eyni STREAM-i
göndərir, node motorun hədəfinə istiqamətdən və yükdən asılı ofset əlavə edir. Alqoritm və nəticələr:
[../README.md](../README.md#reduktor-boşluğunun-kompensasiyası).

## Etibarlılıq qaydaları

1. **Bit xətaları:** CAN hardware-i CRC-15 yoxlayır və xətalı çərçivəni avtomatik yenidən göndərir. Protokol buna ayrıca CRC əlavə etmir.
2. **Bütün komandalar idempotentdir:** mövqelər mütləq dəyərdir, artım (delta) yox. ENABLE aktiv motora təsir etmir. Təkrar gələn və ya təkrar göndərilən çərçivə zərərsizdir.
3. **Ardıcıllıq nömrəsi:** node eyni `seq` ilə gələn STREAM-i atır (CAN-da nadir hallarda çərçivə iki dəfə qəbul olunur) və aradakı boşluğu itən çərçivə kimi sayır.
4. **İtən STREAM:** node iki nöqtə arasını xətti interpolyasiya edir (1 period gecikmə ilə). Çərçivə gəlməsə, eyni sürətlə EXTRAP (default 2) period ekstrapolyasiya edir. Çərçivə vaxtından əvvəl gəlsə (master jitter-i, iki çərçivə eyni ms-də), seqment əvvəlkinin qalan vaxtı qədər uzanır: sürət sıçrayışı olmur, açıq döngülü step motor addım itirmir.
5. **Watchdog:** 1 + EXTRAP period (default 3 period, 500 Hz-də 6 ms) ərzində STREAM gəlməsə, node `acc_stop` təcili ilə özü dayanır və TIMEOUT bitini qoyur. Real vaxt master (ESP32) üçün default kifayətdir; real-vaxt nüvəsi olmayan PC master (ROS 2, USB-CAN) EXTRAP-ı artırır (ROS plaqini: 5 → 12 ms), çünki controller_manager dövrü bəzən 3–6 ms gecikir.
6. **Sıçrayışdan qorunma:** stream-ə qoşulanda hədəf cari mövqedən `MAX_JUMP`-dan (default 2°) uzaqdırsa, node rədd edir və REJECTED bitini qoyur.
7. **ACK və təkrar:** master CMD/PREQ-ə 10 ms ərzində cavab almasa, 4 dəfəyə qədər yenidən göndərir.
8. **Başlanğıc ardıcıllığı:** INFO (və ya REQ_INFO) → master `target = pos` qoyur → parametrlər → ENABLE → STREAM.

## Bus yükü

Ölçmə şəraiti: 6 oynaq, 500 Hz stream, simulyasiya, bit stuffing daxil.

| Protokol | Yük |
|---|---|
| Sadə: hər oynağa 8 bayt komanda + 8 bayt status, hər period | 71% |
| Bu protokol, STATUS_DIV = 1 | 45% |
| Bu protokol, STATUS_DIV = 2 (default) | 28% |
| Bu protokol, STATUS_DIV = 3 | 23% (≈ 1/3) |
