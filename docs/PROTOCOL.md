# Robot oynaqları üçün CAN protokolu (v1)

CAN 2.0A (11-bit ID), 1 Mbit/s. Bir master (ESP32-S3) və 126-ya qədər node (STM32 sürücülər).
Motor növündən asılı deyil: DC və step motorlar eyni mesajlarla idarə olunur.

Kod: `firmware/can/canproto.{h,c}` (kodlama), `can_node.{h,c}` (sürücü tərəfi),
`can_master.{h,c}` (master tərəfi), `firmware/node_sys.{h,c}` (node-un sistem qatı: tormoz, platforma
parametrləri, SAVE/REBOOT). Testlər: `make test`, `make test-tool`. Bütün sistemin simulyasiyası: `make bus`.
Servis aləti (parametrlər, flash, diaqnostika): `build/node_tool` — [EMBEDDED.md](EMBEDDED.md#node_tool-servis-aləti).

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
| 7 | SAVE | — parametrləri flash-a yaz (aşağıda) |
| 8 | REBOOT | — ACK-dan ~20 ms sonra proqram reset |
| 9 | RESET_PARAMS | — flash-a boş qeyd yaz: növbəti açılışda hər şey default (node ID daxil) |
| 10 | IDENT | — DC: motor + reduktorun identifikasiyası (~1.5 s, oynaq ±ID_TRAVEL hərəkət edir); step: `ERR_UNSUPPORTED` |

**ACK**: `op`, `result` (0 OK, 1 səhv arqument, 2 səhv vəziyyət, 3 aktiv xəta, 4 dəstəklənmir).

**Gecikdirilmiş ACK.** Üç komandanın ACK-ı əməliyyat bitəndə gəlir, dərhal yox:

| Komanda | ACK nə vaxt | Uğursuz olanda |
|---|---|---|
| ENABLE | oynaq həqiqətən aktiv olanda: tormozlu lövhədə motor yükü saxlayır → tormoz açılır → `BRAKE_REL` ms (default 30) | xəta çıxsa `ERR_FAULT`; 2 s-də aktivləşməsə `ERR_STATE`; arada DISABLE/ESTOP gəlsə `ERR_STATE` |
| SAVE / RESET_PARAMS | flash yazısı bitəndə (adətən < 1 ms; sektor keçidində silmə lazım olsa ~0.5 s) | flash xətası: `ERR_STATE` + `SYS_FLAGS.STORE_ERR` |

Master bu müddətdə təkrar göndərə bilər: təkrar ENABLE/SAVE ikinci əməliyyat başlatmır, sonda yenə bir ACK gəlir.
`can_master`-in 40 ms-lik təkrar pəncərəsi tormozun 30 ms-nə çatır. Daha uzun gözləmə lazım olsa (SAVE),
master cavabsızlığı "uğursuz" yox, "yenidən soruş" kimi qəbul etməlidir (ROS plagini və `master_demo` belə edir).

**Platforma komandalarının şərti.** SAVE, REBOOT, RESET_PARAMS yalnız oynaq tam söndürülmüş halda qəbul olunur
(əks halda `ERR_STATE`): flash yazılarkən CPU flash-dan oxuya bilmir, ISR-lər bir neçə ms gecikir. SAVE gedərkən
ENABLE də rədd edilir. SAVE idempotentdir: flash-dakı qeyd ilə eyni məzmunu yenidən yazmır (CRC müqayisəsi).

**Xəta kodları** (`STATUS.fault`, `INFO.fault`, bitlər):

| Bit | DC (`MC_FAULT_*`) | Step (`SC_FAULT_*`) | Kim qoyur |
|---|---|---|---|
| 0 | OVERCURRENT: \|i\| > I_TRIP | — | nüvə, 20 kHz |
| 1 | UNDERVOLTAGE: Vbus < VBUS_MIN | UNDERVOLTAGE: Vbus < 10 V (5 ms) | DC: nüvə; step: node_sys |
| 2 | FOLLOWING: mövqe xətası > FOLLOW_ERR | FOLLOWING (çıxış encoderi ilə) | nüvə |
| 3 | OUT_ENCODER: çıxış encoderi etibarsız | eyni | nüvə |
| 4 | CORR_LIMIT: ikili döngü düzəlişi > CORR_MAX | eyni | nüvə |
| 5 | DRIVER: gate driver nFAULT (BKIN), HSE yoxdur, cərəyan sensoru pisdir | DRIVER: TMC2209 DIAG / DRV_STATUS / UART | node_sys |
| 6 | OVERTEMP: temperatur ≥ TEMP_MAX (10 °C histerezis) və ya NTC qırıq | eyni | node_sys |
| 7 | OVERVOLTAGE: Vbus > VBUS_MAX | Vbus > 32 V | DC: nüvə; step: node_sys |

Platforma xətaları (5–7, step-də 1) şərt davam etdikcə hər 1 ms yenidən qoyulur: CLEAR_FAULT yalnız səbəb
aradan qalxandan sonra təsir edir.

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
| 0x17 | OUT_ZERO | count: çıxış encoderinin 0° nöqtəsi; **−1 yazmaq = "indiki mövqe 0°-dir"** |
| 0x18 | OUT_RAW | yalnız oxu: çıxış encoderinin xam dəyəri (etibarsızdırsa −1) |
| 0x19 / 0x1A | MOTOR_DIR / OUT_DIR | ±1: motor encoderinin (step: DIR pininin) / çıxış encoderinin istiqaməti |
| 0x1B | FOLLOW_ERR | cdeg: following error həddi |
| 0x1C | CORR_MAX | cdeg: ikili döngü düzəlişinin həddi |
| 0x1D | ACC_STOP | cdeg/s²: QUICK_STOP / ESTOP HOLD təcili |
| 0x1E | FEEDBACK | 0 = motor/açıq döngü, 1 = çıxış (yalnız DC), 2 = ikili |
| 0x1F | BL_FRIC | mA: öyrənilmiş sürtünmə f̂ (saxlanır) |
| 0x20 | NODE_ID | 1..126: SAVE + REBOOT-dan sonra qüvvəyə minir |
| 0x21 / 0x22 | VBUS / TEMP | yalnız oxu: mV / 0.1 °C (sensor yoxdursa INT32_MIN) |
| 0x23 | TEMP_MAX | 0.1 °C: OVERTEMP həddi (20.0..150.0) |
| 0x24 | RESET_CAUSE | yalnız oxu: bitlər aşağıda |
| 0x25 | CRASH_PC | yalnız oxu: son HardFault-un PC-si |
| 0x26 | SYS_FLAGS | yalnız oxu: bitlər aşağıda |
| 0x27 | FW_VERSION | yalnız oxu: `major << 16 \| minor << 8 \| patch` |
| 0x28 | ISR_LOAD | yalnız oxu: ISR-in maks. yükü ‰ \| növbəti triggerə çatmama sayı << 16 |
| 0x29 | CAN_ERR | yalnız oxu: TEC \| REC << 8 \| bus-off sayı << 16 |
| 0x2A | RX_DROP | yalnız oxu: itən çərçivələr (FIFO, proqram növbəsi, TX) |
| 0x2B | STACK_FREE | yalnız oxu: stekin heç vaxt toxunulmamış hissəsi, bayt |
| 0x2C | ENC_ERR | yalnız oxu: çıxış encoderinin xətaları (paritet, EF, SPI) |
| 0x2D / 0x2E | BRAKE_REL / BRAKE_ENG | ms (0..2000): tormoz açılandan sonra "enabled" / bağlanandan sonra söndürmə. Tormozsuz lövhədə dəstəklənmir |
| 0x2F | UPTIME | yalnız oxu, s |
| 0x30 | GEAR | ‰: reduksiya × 1000 |
| 0x31 | MOTOR_CPR | DC: encoder count/dövr (4×); step: tam addım/dövr |
| 0x32 | MICROSTEPS | step: 1..256 (2-nin qüvvəti) |
| 0x33–0x37 | R / L / KT / J_MOTOR / J_LOAD | mΩ / µH / µNm/A / g·mm² / g·mm² |
| 0x38 | I_TRIP | mA: ani cərəyan qoruması (≥ I_MAX) |
| 0x39 / 0x3A | VBUS_MIN / VBUS_MAX | mV (VBUS_MAX 0 = yoxlama yoxdur) |
| 0x3B–0x3F | BW_CUR / BW_VEL / BW_POS / BW_CORR / BW_OBS | mHz: döngü zolaqları; gainlər yenidən hesablanır |
| 0x40 | DUTY_MAX | ‰ |
| 0x41 | BL_KEEP | mA: öyrənilmiş "saxla" həddi (0 = hələ yoxdur; saxlanır) |
| 0x50 | ID_STATE | yalnız oxu: bayt 0 vəziyyət (0 IDLE, 1 RUNNING, 2 DONE, 3 FAILED), bayt 1 xəta (aşağıda), bayt 2 irəliləyiş % |
| 0x51 | ID_VOLT | mV: test gərginliyi, 0 = avto (min(Vbus/4, 6 V)); saxlanmır |
| 0x52 | ID_TRAVEL | cdeg: çıxışın başlanğıcdan hər tərəfə yolu, 100..18000 (default 1500); saxlanmır |
| 0x53–0x55 | ID_R / ID_L / ID_KT | yalnız oxu: mΩ / µH / µNm/A |
| 0x56 | ID_J | yalnız oxu: g·mm², tam ətalət motor valında (J_MOTOR + J_LOAD/N²) |
| 0x57–0x59 | ID_TC / ID_B / ID_TG | yalnız oxu: µNm Coulomb sürtünməsi / nNm·s/rad özlü / µNm sabit yük (işarəli), motor valında |
| 0x5A | ID_GEAR | yalnız oxu: ‰, ölçülmüş reduksiya (0 = çıxış encoderi yoxdur) |
| 0x5B | ID_BACKLASH | yalnız oxu: cdeg çıxışda, itirilmiş hərəkət (boşluq + elastik burulma); −1 = ölçülmədi |
| 0x5C / 0x5D | ID_MOTOR_DIR / ID_OUT_DIR | yalnız oxu: MOTOR_DIR / OUT_DIR-in düzgün dəyəri (±1; OUT_DIR 0 = ölçülmədi) |
| 0x5E–0x60 | ID_VD / ID_IOFF / ID_FIT | yalnız oxu: mV körpünün ölü vaxtı + fırça / mA sensorun qalıq ofseti / mV modelin rms qalığı |

0x17-dən yuxarı yazıla bilən parametrlər yalnız söndürülmüş oynaqda dəyişir (əks halda `ERR_ARG`, dəyər
dəyişmir). Node yazını qəbul etməzdən əvvəl bütün konfiqurasiyanı yoxlayır (`I_MAX ≤ I_TRIP`,
`POS_MIN < POS_MAX`, `VBUS_MAX > VBUS_MIN` ...): rədd edilən yazı heç nəyi dəyişmir, PRESP faktiki dəyəri qaytarır.
Motor modeli dəyişəndə (R, L, KT, J, GEAR, BW_*) gainlər avtomatik yenidən hesablanır.

**Saxlanılan parametrlər.** SAVE yalnız node-un "persist" siyahısındakı parametrləri yazır
(`NSYS_PERSIST_DC` / `NSYS_PERSIST_STEP`, `firmware/node_sys.c`; `node_tool dump`-da `*` ilə). Açılışda onlar
həmin ardıcıllıqla iki keçiddə yüklənir: motor modeli → encoderlər → limitlər → boşluq → platforma.
STATUS_DIV, MAX_JUMP, EXTRAP saxlanmır: onları master hər qoşulanda özü qoyur.

**RESET_CAUSE** bitləri: 0 POWER, 1 PIN (NRST), 2 BROWNOUT, 3 SOFTWARE (REBOOT), 4 WATCHDOG (IWDG),
5 CRASH (HardFault/NMI → CRASH_PC), 6 LOWPOWER, 7 WWDG.

**SYS_FLAGS** bitləri: 0 PARAMS_LOADED, 1 PARAMS_REJECT (qeyddəki bəzi parametrlər qəbul edilmədi),
2 STORE_ERR, 3 HSE_FAIL (kvars işə düşmədi → ENABLE bloklanır), 4 CAN_SELFTEST, 5 ISENSE_FAIL,
6 DRV_COMM (TMC2209 UART), 7 NOT_READY (kalibrləmə gedir → ENABLE `ERR_STATE`), 8 SAVE_BUSY, 9 TEMP_SENSOR.

**state** bitləri: 0 ENABLED, 1 FAULT, 2 STREAMING, 3 TIMEOUT, 4 REJECTED, 5 MOVING.

**IDENT** (yalnız DC, oynaq söndürülmüş, xəta yoxdur, SAVE/REBOOT gözləmir). ACK dərhal gəlir: `OK` — başladı
(tormozlu lövhədə əvvəl tormoz açılır, `BRAKE_REL` ms gözlənilir; ID_STATE bu vaxt da RUNNING-dir). Gedişat və
nəticə ID_STATE-dən oxunur (100 ms-də bir kifayətdir). Bitəndə oynaq söndürülür, tormoz bağlanır; nəticələr
ID_* parametrlərindədir (motor valında, son icranın) — konfiqurasiyanı node özü **dəyişmir**: R, L, KT,
J_LOAD, GEAR, MOTOR_DIR, OUT_DIR, BACKLASH-ı master / `node_tool ident --apply` yazır. Gedərkən: DISABLE,
QUICK_STOP, ESTOP və istənilən xəta dayandırır (`ABORT`); ENABLE, SAVE, parametr yazıları `ERR_STATE`;
təkrar IDENT `ERR_STATE` verir (ACK itibsə: ID_STATE = RUNNING → başlayıb). Alqoritm: `firmware/mc_ident.h`.

| ID_STATE xətası | Mənası |
|---|---|
| 1 ABORT | DISABLE / QUICK_STOP / ESTOP / xəta ilə dayandırıldı |
| 2 CURRENT | cərəyan həddində qaldı, rotor fırlanmır: tormoz bağlı, mexanika ilişib |
| 3 NOMOTION | motor encoderi hərəkət görmür: encoder kabeli, MOTOR_CPR |
| 4 STEADY | sabit sürətə çatmadı: ID_TRAVEL kiçikdir / yük çox ağırdır |
| 5 ISENSE | cərəyan gərginliyin əksinə dəyişir: cərəyan sensorunun polaritəsi tərsdir |
| 6 FIT | model uyğun gəlmir: ölçmələr ziddiyyətlidir (səs-küy, encoder sürüşməsi) |
| 7 L | cərəyan dalğalanması yoxdur: körpü / motor qoşulmayıb |
| 8 STATE | başlamaq olmur (daxili; CMD səviyyəsində `ERR_STATE` kimi gəlir) |
| 9 MOVED | oynaq öz-özünə hərəkət edir (qravitasiya) və ya yol 1.5·ID_TRAVEL-ı keçdi |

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
7. **ACK və təkrar:** master CMD/PREQ-ə 10 ms ərzində cavab almasa, 4 dəfəyə qədər yenidən göndərir. ENABLE ACK-ı tormozlu lövhədə ~30 ms sonra gəlir (yuxarıda).
8. **Başlanğıc ardıcıllığı:** INFO (və ya REQ_INFO) → master `target = pos` qoyur → parametrlər → ENABLE → STREAM.
9. **Tormoz:** DISABLE-da motor `BRAKE_ENG` ms (default 50) mövqeyi saxlayır, tormoz bağlanır, sonra motor söndürülür: qravitasiya altındakı oynaq düşmür. Xəta olanda isə motor dərhal söndürülür və tormoz eyni anda bağlanır.
10. **Node-un quraşdırılması:** parametrləri yaz → SAVE → (NODE_ID dəyişibsə) REBOOT. Yalnız RAM-da dəyişən parametr növbəti açılışda itir.

## Bus yükü

Ölçmə şəraiti: 6 oynaq, 500 Hz stream, simulyasiya, bit stuffing daxil.

| Protokol | Yük |
|---|---|
| Sadə: hər oynağa 8 bayt komanda + 8 bayt status, hər period | 71% |
| Bu protokol, STATUS_DIV = 1 | 45% |
| Bu protokol, STATUS_DIV = 2 (default) | 28% |
| Bu protokol, STATUS_DIV = 3 | 23% (≈ 1/3) |
