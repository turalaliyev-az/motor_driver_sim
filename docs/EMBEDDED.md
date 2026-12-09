# Node firmware-i: STM32F407 lövhələri

Bu sənəd oynaq sürücü lövhələrinin firmware-ini təsvir edir:

- necə qurulur;
- içində nə işləyir və hansı ardıcıllıqla;
- hansı təhlükəsizlik mexanizmləri var;
- parametrlər harada saxlanılır;
- ilk dəfə real aparatda necə işə salınır.

Motor idarəetməsinin alqoritmləri (cərəyan, sürət, mövqe döngüləri, boşluq kompensasiyası) [../README.md](../README.md)-dədir, CAN mesajları isə [PROTOCOL.md](PROTOCOL.md)-dədir.

## Mündəricat

1. [Nə var](#nə-var)
2. [Qurmaq və yükləmək](#qurmaq-və-yükləmək)
3. [Qatlar](#qatlar)
4. [İcra kontekstləri və prioritetlər](#i̇cra-kontekstləri-və-prioritetlər)
5. [Pin xəritəsi və aparat tələbləri](#pin-xəritəsi-və-aparat-tələbləri)
6. [Açılış ardıcıllığı](#açılış-ardıcıllığı)
7. [Təhlükəsizlik zənciri](#təhlükəsizlik-zənciri)
8. [Flash xəritəsi və parametrlərin saxlanması](#flash-xəritəsi-və-parametrlərin-saxlanması)
9. [Diaqnostika](#diaqnostika)
10. [node_tool: servis aləti](#node_tool-servis-aləti)
11. [İlk işə salma: addım-addım](#i̇lk-işə-salma-addım-addım)
12. [Nə yoxlanılıb, nə real aparat tələb edir](#nə-yoxlanılıb-nə-real-aparat-tələb-edir)

## Nə var

İki lövhə növü eyni mənbədən qurulur:

| Lövhə | Oynaqlar | Güc hissəsi | Əks əlaqə |
|---|---|---|---|
| **DC** (`-DBOARD_DC`) | J1..J4 | fırçalı DC, H-körpü (TIM1, 20 kHz, 500 ns ölü vaxt), INA240 + 2 mΩ shunt | motor encoderi (TIM3, ×4) + çıxış valında AS5047P (SPI2) |
| **STEP** (`-DBOARD_STEP`) | J5..J7 | TMC2209 (STEP/DIR, UART konfiqurasiya) | açıq döngü və ya + çıxış valında AS5047P |

Hər ikisi STM32F407VG-dir (168 MHz Cortex-M4F, 1 MB flash, 192 KB RAM). Kod HAL-sız, birbaşa registrlərlə yazılıb (CMSIS başlıqları). Səbəbləri:

- ISR-in hər mikrosaniyəsi bilinir;
- vaxt asılılıqlarını HAL gizlətmir;
- hər periferiya ayarının səbəbi kodun yanında yazılıb.

```
firmware/
  motor_ctrl.c, stepper_ctrl.c, backlash.c   motor nüvələri (portativ, PC-də test olunur)
  mc_ident.c                                 DC oynağının identifikasiyası (MC_MODE_IDENT, ISR-də)
  axis_dc.c, axis_stepper.c, axis_param.c    nüvəni can_node-un "oynaq" interfeysinə bağlayır, parametrlər
  node_sys.c                                 sistem qatı: tormoz, platforma qorumaları/parametrləri, SAVE/REBOOT
  param_store.c                              flash-da A/B log (qida kəsilməsinə davamlı)
  can/can_node.c, canproto.c                 CAN protokolu (node tərəfi)
  stm32/
    sys/     startup.c (vektorlar, Reset_Handler), sys.c (saat, IWDG, fault-lar, reset səbəbi), stm32f407.ld
    drv/     can_bx (bxCAN), flash_f4 (RAM-dan icra), enc_spi (AS5047P), power_dc (TIM1/ADC/TIM3),
             power_step (TIM8/TIM6/USART2), gpio.h
    lib/     periph_calc, as5047, step_plan, ntc, tmc2209 — saf hesablama, PC-də test olunur
    app/     board.h (pinlər, sabitlər), node_main.c (ümumi), port_dc.c / port_step.c (lövhəyə xas)
    vendor/  CMSIS başlıqları
```

`lib/` və `firmware/*.c` aparatdan asılı deyil və PC-də test olunur (`make test`). `drv/` və `app/port_*.c` registrlərə yazır; onları yalnız real lövhə yoxlaya bilər. Siyahı [aşağıdadır](#nə-yoxlanılıb-nə-real-aparat-tələb-edir).

## Qurmaq və yükləmək

```bash
sudo apt install gcc-arm-none-eabi cppcheck      # bir dəfə
make stm32                    # build/stm32/dc/node_dc.{elf,hex,map}, build/stm32/step/node_step.{elf,hex,map}
make stm32 NODE_ID=3          # flash-da qeyd yoxdursa istifadə olunan default ID (adətən lazım deyil: set-id)
make stm32-check              # cppcheck, hər iki lövhə
```

Kompilyasiya `-Wall -Wextra -Wpedantic -Wconversion -Wdouble-promotion -Werror` ilə gedir. `double`-a gizli keçid xəta sayılır, çünki M4F-də double proqramla hesablanır və yavaşdır.

`make stm32` sonda stekin statik analizini də edir (`tools/stack_report.py`, `-fcallgraph-info=su` əsasında). Analiz hər interrupt prioritetinin ən dərin yolunu tapır və hamısının eyni anda iç-içə düşdüyü halı toplayır. Hazırkı nəticə:

| Lövhə | Kod | RAM (.bss) | Stek, ən pis hal | Ayrılmış stek |
|---|---|---|---|---|
| DC | 34.8 KB (identifikasiya 9.1 KB) | 11.6 KB | 2360 B | 8 KB (CCM) |
| STEP | 24.3 KB | 10.5 KB | 2080 B | 8 KB (CCM) |

Stekin 50%-dən çoxu lazım olsa, `make stm32` xəta verir.

**Yükləmə.** Lövhəyə `.elf` və ya `.hex` yazılır, `.bin` heç vaxt yazılmır. Səbəb: `.bin` 0x08000000-dan başlayan bütöv bir təsvirdir, ona görə parametr sektorlarının (1–2) yerini sıfırlarla doldurub saxlanılmış parametrləri silərdi.

```bash
# OpenOCD + ST-Link: yalnız ELF-in tutduğu sektorları silir, parametr sektorlarına toxunmur
openocd -f interface/stlink.cfg -f target/stm32f4x.cfg \
        -c "program build/stm32/dc/node_dc.elf verify reset exit"
```

"Mass erase" (və ya "full chip erase") parametrləri də silir: node növbəti açılışda default parametrlərlə və default ID ilə qalxır. Bunu yalnız bilərəkdən edin, əvvəlcə `node_tool backup` götürün.

**Debug.** SWD (PA13/PA14). Debugger CPU-nu dayandıranda:

- TIM1 PWM çıxışları da dayanır (`DBG_TIM1_STOP`): körpü "ilişmiş" doldurma əmsalında qalmır.
- IWDG dondurulur (`DBG_IWDG_STOP`): breakpoint reset etmir.

## Qatlar

```
            CAN (1 Mbit/s)
                 │
   ┌─────────────▼──────────────┐
   │ can_node                   │  çərçivələr, stream interpolyasiyası, watchdog, ACK-lar
   ├────────────────────────────┤
   │ node_sys                   │  tormoz ardıcıllığı, temperatur/Vbus/sürücü qorumaları,
   │                            │  platforma parametrləri, SAVE / REBOOT / RESET_PARAMS
   ├────────────────────────────┤
   │ axis_dc / axis_stepper     │  parametr cədvəli (yoxla → tətbiq et), vahid çevirmələri
   ├────────────────────────────┤
   │ motor_ctrl / stepper_ctrl  │  cərəyan/sürət/mövqe döngüləri, ikili döngü, backlash
   ├────────────────────────────┤
   │ port_dc / port_step        │  ISR, ölçmələrin miqyası, kalibrləmə, sürücü çipi
   ├────────────────────────────┤
   │ drv/  sys/                 │  registrlər
   └────────────────────────────┘
```

Yuxarıdakı dörd qat həm STM32-də, həm də PC-dəki virtual lövhədə (`host/node_hw.c`: `node_emu`, Gazebo plagini) bayt-bayt eyni koddur. PC-də aparatın yerini fizika modeli tutur, flash-ın yerini isə RAM (və ya `node_emu -s` ilə fayl). Buna görə:

- CAN protokolu, tormoz ardıcıllığı, SAVE/REBOOT, parametrlərin yoxlanması real lövhədən əvvəl tam sınanır;
- `node_tool` real lövhəyə qoşulmazdan əvvəl `node_emu`-ya qarşı yoxlanılır (`make test-tool`).

## İcra kontekstləri və prioritetlər

| Kontekst | Tezlik | Prioritet | Nə edir |
|---|---|---|---|
| TIM1 BRK (yalnız DC) | hadisə | 0 (ən yüksək) | gate driver nFAULT: aparat körpünü artıq söndürüb, ISR yalnız qeyd edir |
| İdarəetmə ISR: DC-də ADC1 JEOC, STEP-də TIM6 | 20 kHz | 1 | ölçmələr → nüvə (`mc_isr` / `sc_isr`) → PWM / STEP paketi |
|   └ onun içində 1 kHz tik | 1 kHz | 1 | çıxış encoderi → CAN RX növbəsi → `cn_tick_1ms` → `nsys_tick_1ms` → tormoz çıxışı |
| CAN1 RX0 | hadisə | 2 | FIFO → proqram növbəsi (SPSC, kilidsiz) |
| CAN1 TX / SCE | hadisə | 3 | proqram növbəsi → poçt qutuları; xəta sayğacları |
| Əsas döngü | boş vaxtda | — | IWDG, flash yazısı (SAVE), REBOOT, TMC2209 UART, stek ölçməsi, LED, `__WFI` |

Qaydalar:

- **CAN çərçivələri idarəetmə ISR-inin içində emal olunur** (1 kHz tikdə), RX interruptunda yox. Beləliklə `can_node` və nüvə həmişə eyni kontekstdə işləyir və aralarında kilid lazım deyil. RX interruptu yalnız çərçivəni növbəyə qoyur (128 yer).
- **Poçt qutularına yalnız TX interruptu yazır.** `cn_send` çərçivəni növbəyə qoyur və TX interruptunu "oyadır". İki kontekst eyni poçt qutusu uğrunda yarışmır.
- **Əsas döngü ilə ISR arasında yalnız tək istiqamətli bayraqlar var.** Məsələn SAVE belə gedir:
  1. ISR snapshot götürür və `REQ` qoyur.
  2. Əsas döngü flash-a yazır və `DONE` qoyur.
  3. ISR ACK göndərir.
- **Ağır hesablama ISR-də parçalanır.** İdentifikasiyanın sonundakı kiçik kvadratlar (~6 k tik) beş ISR tikinə
  bölünüb (elektrik → mexanikanın 3 iterasiyası → reduksiya/boşluq, hər biri ~1.5 k tik), çıxış bu vaxt 0 V-dur.
  Bütöv halda 1 kHz-lik CAN tiki ilə eyni perioda düşüb 50 µs-ə sığmazdı.
- **ISR büdcəsi:** 50 µs-də 8400 CPU tiki. Ölçülür:
  - `ISR_LOAD` parametri: DWT sayğacı ilə maks. yük ‰ və trigger-ə çatmama sayı;
  - `PD13` (DEBUG) pini: ISR boyunca 1-də qalır, osiloskopla görünür.

## Pin xəritəsi və aparat tələbləri

Pinlər `firmware/stm32/app/board.h`-dadır. Sxeminiz fərqlidirsə yalnız bu faylı dəyişin.

| Funksiya | Pin | Niyə bu pin |
|---|---|---|
| CAN1 RX / TX | PB8 / PB9 (AF9) | CAN1-in digər variantları başqa işə ayrılıb: PA11/PA12 USB (gələcək servis portu), PD0/PD1 tormoz və gate EN |
| CAN transiver STB | PB7 | 0 = işlək. Reset zamanı transiver bus-u pozmasın deyə xarici pull-up olmalıdır (STB=1 = gözləmə) |
| AS5047P SPI2 SCK/MISO/MOSI, CS | PB13/14/15 (AF5), PB12 | SPI2 APB1-dədir: 42 MHz / 8 = 5.25 MHz, sensorun 10 MHz həddindən aşağı |
| Vbus bölücüsü | PA1 (ADC IN1) | 100 kΩ / 10 kΩ, pində 100 nF: 36 V-a qədər |
| NTC | PA3 (ADC IN3) | 10 kΩ B3950, 10 kΩ pull-up VDDA-ya |
| LED / DEBUG | PD12 / PD13 | |
| **DC:** TIM1 CH1/CH1N, CH2/CH2N | PE9/PE8, PE11/PE10 (AF1) | qabaqcıl taymer: komplementar çıxışlar, ölü vaxt, BKIN |
| **DC:** TIM1 BKIN | PE15 (AF1) | gate driver nFAULT (aktiv 0): körpü aparatla söndürülür |
| **DC:** cərəyan | PA0 (ADC IN0) | INA240A2: 0.1 V/A, istinad VDDA/2 → ±16.5 A |
| **DC:** motor encoderi | PA6/PA7 (TIM3, AF2) | encoder rejimi ×4, giriş filtri |
| **DC:** tormoz / gate EN | PD0 / PD1 | 1 = tormoz açıq / driver işlək |
| **STEP:** STEP / DIR / EN / DIAG | PC6 (TIM8 CH1, AF3) / PC7 / PC8 / PC9 | TIM8: bir ISR-də n impulsluq paket (RCR + one-pulse) |
| **STEP:** TMC2209 UART | PA2 (USART2, yarım-dupleks) | PDN_UART-a 1 kΩ ilə; MS1/MS2 (PC11/PC12) = 0 → ünvan 0 |
| SWD | PA13 / PA14 | |

**Aparat tələbləri.** Bunlar sxemdə olmalıdır, firmware onları əvəz edə bilməz. Səbəb: reset zamanı və açılışın ilk mikrosaniyələrində pinlər hələ "giriş" halındadır, yəni boşda qalır.

| Siqnal | Tələb | Olmasa |
|---|---|---|
| Tormoz (PD0) | xarici **pull-down** (tormoz bağlı) | reset zamanı tormoz boşala bilər: qravitasiya altında oynaq düşür |
| Gate driver EN (PD1) | xarici **pull-down** | proqramlama / reset zamanı körpü təsadüfi aça bilər |
| TIM1 çıxışları (PE8–PE11) | gate driver girişlərində pull-down (çox driver-də daxilidir) | eyni |
| TMC2209 EN (PC8) | xarici **pull-up** (driver söndürülü) | reset zamanı motor cərəyanla qalır |
| CAN STB (PB7) | xarici **pull-up** | reset zamanı bus-a zibil |
| BKIN (PE15) | gate driver nFAULT, açıq-drenaj + pull-up | nFAULT görünmür |
| CAN bus | iki ucda 120 Ω (söndürülü halda CANH–CANL arası ~60 Ω ölçülür) | əks-səda, xəta sayğacları artır, bus-off |
| HSE | 8 MHz kvars | HSI ilə CAN bit vaxtı dəqiq deyil: firmware ENABLE-ı bloklayır (`HSE_FAIL`) |
| VDDA / VREF+ | 3.3 V, təmiz (LC filtr) | cərəyan və Vbus ölçməsinə səs-küy düşür |

## Açılış ardıcıllığı

`firmware/stm32/app/node_main.c`:

1. **Güc çıxışları təhlükəsiz vəziyyətə:** tormoz bağlı, gate EN = 0, PWM pinləri pull-down-lu giriş; STEP lövhəsində TMC EN = 1. Bu, saatdan da əvvəl edilir.
2. **Saat 168 MHz:**
   - HSE 8 MHz → PLL (M 8, N 336, P 2, Q 7), flash 5 gözləmə dövrü, CSS açıq.
   - HSE işə düşməsə sistem HSI ilə qalxır, `HSE_FAIL` bayrağı qoyulur, ENABLE bloklanır (DRIVER xətası). Səbəb: HSI ±1%-dir, CAN üçün isə ~0.5% lazımdır.
3. **Reset səbəbi və qəza qeydi** oxunur (`RCC->CSR` + `.noinit`-dəki qeyd).
4. **IWDG (~10 ms) işə salınır.**
5. **BOR səviyyə 3 (2.7 V)** option byte-da yoxlanılır və lazım olsa yazılır (bir dəfə). Səbəb: qida yavaş düşəndə CPU flash yazısının ortasında "yarı canlı" qalmasın.
6. **Fault istisnaları:** MemManage, BusFault və UsageFault ayrıca açılır (HardFault-a yığılmasın), sıfıra bölmə tutulur.
7. **Nüvə default konfiqurasiya ilə qurulur.** Üstünə flash-dakı parametrlər iki keçidlə yazılır, sonra ehtiyat sektor lazım olsa silinir (~0.25 s, IWDG RAM döngüsündən yenilənir).
8. **CAN:**
   - əvvəlcə silent-loopback özünü yoxlama (`CAN_SELFTEST` bayrağı);
   - sonra normal rejim, aparat filtrləri yalnız bu node-a aid ID-ləri buraxır: ESTOP, öz STREAM qrupu, öz CMD və PREQ;
   - bus yoxdursa da davam edir: qoşulanda özü sinxronlaşır.
9. **Encoder, ölçmələr, idarəetmə ISR-i işə düşür.**
   - DC lövhəsində ilk ~100 ms cərəyan sensorunun sıfırı kalibrlənir (körpü söndürülü). Bu müddətdə `NOT_READY` qoyulur, ENABLE rədd olunur.
   - STEP lövhəsində TMC2209 UART ilə konfiqurasiya olunur, hər yazı IFCNT sayğacı ilə təsdiqlənir.
10. **Əsas döngü.** IWDG yalnız idarəetmə ISR-inin ürək döyüntüsü (`g_hb`) artırsa yenilənir. Deməli ISR və ya əsas döngü donsa, ~10 ms-də reset olur.

## Təhlükəsizlik zənciri

| Hadisə | Kim aşkarlayır | Reaksiya | Müddət |
|---|---|---|---|
| Gate driver xətası (qısa qapanma, UVLO, qızma) | TIM1 BKIN, aparat | MOE = 0: bütün TIM1 çıxışları idle (0) vəziyyətinə (OSSI/OSSR) | ns, proqramdan asılı deyil |
| Qısa qapanma, cərəyan > I_TRIP | `mc_isr` | körpü söndürülür, OVERCURRENT | ≤ 50 µs |
| Vbus < VBUS_MIN / > VBUS_MAX | DC: `mc_isr`; STEP: `node_sys` (5 ms debounce) | söndür, UNDERVOLTAGE / OVERVOLTAGE | 50 µs / 5 ms |
| Temperatur ≥ TEMP_MAX, NTC qırıq | `node_sys` | söndür + tormoz, OVERTEMP; 10 °C soyuyana qədər CLEAR_FAULT qəbul olunmur | 1 ms |
| TMC2209: DIAG, ot / s2g / s2vs | port_step (UART sorğusu 20 ms) | söndür, DRIVER | ≤ 20 ms |
| TMC2209 VM qidası kəsilib-gəlib (GSTAT.reset) | port_step | yenidən konfiqurasiya; aktiv idisə DRIVER (açıq döngüdə mövqe itib) | ≤ 20 ms |
| Mövqe xətası > FOLLOW_ERR, encoder etibarsız, ikili döngü düzəlişi > CORR_MAX | nüvə | söndür + tormoz | 1 ms |
| STREAM kəsildi | `can_node` | EXTRAP period ekstrapolyasiya, sonra `ACC_STOP` ilə dayan, TIMEOUT | 6 ms (500 Hz) |
| ESTOP çərçivəsi | `can_node` | HOLD: dayan və saxla; OFF: söndür + tormoz | ≤ 1 ms |
| ISR və ya əsas döngü dondu | IWDG | reset → güc çıxışları təhlükəsiz → `RESET_CAUSE = WATCHDOG` | ~10 ms |
| HardFault / MemManage / BusFault / UsageFault / naməlum IRQ | `crash_c` | `port_emergency_off()`, PC-ni `.noinit`-ə yaz, reset → `RESET_CAUSE = CRASH`, `CRASH_PC` | µs |
| HSE işləyərkən dayandı | CSS → NMI | eyni (`crash_c`), açılışda HSI → `HSE_FAIL`, ENABLE bloklanır | µs |
| Qida düşür | BOR 2.7 V | reset, `RESET_CAUSE = BROWNOUT` | aparat |

Xəta olanda motor dərhal söndürülür və tormoz eyni anda bağlanır. Normal DISABLE-da isə ardıcıllıq fərqlidir:

1. motor mövqeyi saxlayır;
2. tormoz bağlanır;
3. `BRAKE_ENG` ms (default 50) sonra motor söndürülür.

ENABLE-da tərs ardıcıllıq gedir: motor saxlayır, tormoz açılır, `BRAKE_REL` ms (default 30) sonra oynaq "enabled" olur və ACK göndərilir. Stream yalnız bundan sonra qəbul olunur. Oynaqda tormoz yoxdursa `BRAKE_REL = BRAKE_ENG = 0` yazın: gecikmələr yox olur.

Platforma xətaları (DRIVER, OVERTEMP, Vbus) şərt davam etdikcə hər 1 ms yenidən qoyulur. CLEAR_FAULT yalnız səbəb aradan qalxandan sonra təsir edir. DC lövhəsində gate driver-in kilidlənmiş xətası üçün CLEAR_FAULT EN-i 2 ms endirir: DRV8xxx tipli driver-lər belə sıfırlanır.

## Flash xəritəsi və parametrlərin saxlanması

```
0x08000000  sektor 0   16 KB   vektor cədvəli
0x08004000  sektor 1   16 KB   parametrlər A  ┐ param_store: A/B log
0x08008000  sektor 2   16 KB   parametrlər B  ┘
0x0800C000  sektor 3+ 976 KB   kod və sabitlər
RAM 0x20000000                 .data, .bss, .ramfunc (flash funksiyaları), .noinit (qəza qeydi)
CCM 0x10000000                 stek 8 KB (0 gözləmə, DMA çatmır)
```

Parametr sektorları kiçik olanlardır: 16 KB sektorun silinməsi ~0.25 s çəkir, 128 KB-lıq isə 1–2 s.

**Qeyd formatı** (`firmware/param_store.h`): `[MAGIC, seq, len | ~len << 16, crc32, faydalı yük…, COMMIT]`.

- Hər SAVE aktiv sektorun sonuna yeni qeyd əlavə edir. Ən böyük `seq`-li etibarlı qeyd qüvvədədir.
- Sektor dolanda qeyd o biri sektora yazılır. Həmin sektor açılışda əvvəlcədən silinir, ona görə işləyərkən demək olar ki, silmə lazım olmur.
- `COMMIT` sözü ən sonda yazılır. Qida yazının istənilən sözündə kəsilsə, yarımçıq qeyd CRC/COMMIT ilə rədd edilir və əvvəlki qeyd qüvvədə qalır.
- Bu, PC-də yazının **hər sözündə** və silmənin ortasında qidanı kəsməklə yoxlanılıb: 3903 hal, pozulmuş nəticə yoxdur (`test_platform` [5]).

**Faydalı yük:** `[NSYS_FMT_MAGIC, dev_type, n, (param_id, dəyər)×n]`. Bunun nəticələri:

- Firmware yeniləndikdə parametrlər qalır: ID-lər protokolun bir hissəsidir, struct düzülüşündən asılı deyil.
- Başqa növ lövhənin qeydi (DC ↔ STEP) tətbiq edilmir: `PARAMS_REJECT`.
- Yeni firmware-in tanımadığı və ya diapazondan kənar saydığı parametr atılır, qalanları yüklənir: `PARAMS_REJECT` qoyulur, `node_tool info` göstərir.

**Flash əməliyyatları RAM-dan icra olunur** (`RAMFUNC`). Səbəb: yazı/silmə gedərkən CPU flash-dan oxuya bilmir.

- **Söz yazısı:** hər söz üçün interruptlar ~16 µs bağlanır.
- **Sektor silmə:** interruptlar bütün silmə boyu bağlı qalır (~0.25–0.5 s); IWDG gözləmə döngüsünün içində yenilənir. Bu müddətdə node CAN-a cavab vermir və gələn çərçivələr itir (`RX_DROP`-da görünür).
- **Şərt:** buna görə SAVE yalnız söndürülmüş oynaqda qəbul olunur.

**Nə saxlanılır.** `NSYS_PERSIST_DC` / `NSYS_PERSIST_STEP` siyahıları (`firmware/node_sys.c`). `node_tool dump`-da `*` ilə işarələnir. Bunlara daxildir:

- motor modeli, encoder istiqamətləri və sıfırı;
- limitlər və döngü zolaqları;
- boşluq kompensasiyası: b̂, öyrənmə əmsalı, öyrənilmiş f̂ və "saxla" həddi;
- node ID, temperatur həddi, tormoz vaxtları.

Öyrənilmiş boşluq parametrləri SAVE ilə saxlanırsa, növbəti açılışda kompensasiya "isti" başlayır.

## Diaqnostika

**LED (PD12):**

| Görünüş | Məna |
|---|---|
| 1 Hz yanıb-sönür | hazırdır, söndürülüb |
| daim yanır | aktivdir (ENABLED) |
| 5 Hz | xəta var: `node_tool info N` |
| 0.5 Hz | hazır deyil: kalibrləmə gedir, sürücü konfiqurasiya olunmayıb |
| yanmır | firmware işləmir (qida, BOOT0, yükləmə) |

**Reset səbəbi və qəza.** `RESET_CAUSE` hər açılışda `RCC->CSR`-dən oxunur. HardFault olubsa, `CRASH_PC` xətanın baş verdiyi ünvanı verir:

```bash
arm-none-eabi-addr2line -f -e build/stm32/dc/node_dc.elf 0x0800ABCD
```

Qəza qeydi `.noinit` RAM bölməsindədir: proqram resetindən sonra qalır, qida kəsiləndə silinir.

**Statistika** (yalnız oxu parametrləri; `node_tool info` hamısını izahla göstərir):

| Parametr | Nə göstərir | Normal |
|---|---|---|
| `ISR_LOAD` | ISR-in maks. yükü ‰, növbəti triggerə çatmama sayı | < 800 ‰, 0 çatmama |
| `CAN_ERR` | TEC, REC, bus-off sayı | 0 / 0 / 0. Artırsa: kabel, terminator, bitrate |
| `RX_DROP` | itən çərçivələr (FIFO, proqram növbəsi, TX) | 0 (SAVE-in sektor silməsi istisna) |
| `STACK_FREE` | stekin heç vaxt toxunulmamış hissəsi | > 4 KB (statik analiz: ~6 KB) |
| `ENC_ERR` | AS5047P: paritet, EF (ERRFL oxunur), SPI | 0. Artırsa: kabel, maqnitin məsafəsi və mərkəzləməsi (AS5047P datasheet-indəki hava boşluğu) |
| `SYS_FLAGS` | açılış və aparat bayraqları | yalnız `PARAMS_LOADED` |

## node_tool: servis aləti

`host/node_tool.c` real lövhələri PC-dən quraşdırmaq və diaqnoz etmək üçündür. USB-CAN adapteri (SocketCAN) və ya virtual lövhələr (`node_emu`, UDP) ilə işləyir.

```bash
make host                                   # build/node_tool  (ROS-da: ros2 run robot_arm_can node_tool)
node_tool -i can0 scan                      # bus-dakı node-lar
node_tool -i can0 info 3                    # tam diaqnostika, izahları ilə
node_tool -i can0 dump 3                    # bütün parametrlər (* = flash-a yazılır)
node_tool -i can0 set 3 i_max 1.5 vel_max 30   # mühəndis vahidləri: A, °/s; -r ilə xam tam ədəd
node_tool -i can0 set 3 out_zero here       # indiki mövqe = 0°
node_tool -i can0 save 3                    # flash-a
node_tool -i can0 set-id 1 3                # yeni lövhə (default ID) → ID 3: yaz + SAVE + REBOOT + yoxla
node_tool -i can0 backup 3 j3.txt           # saxlanılan parametrlər fayla
node_tool -i can0 restore 3 j3.txt          # lövhə dəyişdiriləndə: restore + save
node_tool -i can0 enable 3; node_tool -i can0 move 3 10; node_tool -i can0 monitor 3 5
node_tool -i can0 ident 3 --apply --save    # DC: motor + reduktoru ölç, konfiqurasiyaya yaz (addım 7)
node_tool params                            # bütün parametrlərin siyahısı və vahidləri (bus lazım deyil)
```

| Komanda | Nə edir |
|---|---|
| `reboot N` | REBOOT göndərir və node-un yenidən qalxmasını gözləyir. Node başqa ID ilə qalxsa (məsələn RESET_PARAMS-dan sonra default ID), onu bus-da tapır. |
| `reset-params N` | flash-dakı parametrləri silir; növbəti açılışda hər şey default olur |
| `estop [hold\|off]` | ESTOP çərçivəsi, bütün node-lara |
| `ident N [--volt V] [--travel DƏRƏCƏ] [--apply [--save]] [--yes]` | DC oynağının identifikasiyası: başladır, irəliləyişi göstərir, nəticəni konfiqurasiya ilə müqayisə edir; `--apply` yazır. Terminalda təsdiq soruşur (`--yes` keçir), Ctrl+C → DISABLE. Ətraflı: [addım 7](#i̇lk-işə-salma-addım-addım) |

Çıxış kodları: 0 uğurlu, 1 node cavab vermədi və ya rədd etdi, 2 istifadə xətası. Kodlar skriptlərdə istifadə oluna bilər.

**`node_emu` ilə sınaq** (aparatsız). `-s` hər virtual lövhənin flash-ını faylda saxlayır, ona görə SAVE edilmiş parametrlər prosesin yenidən başlamasından sonra da qalır:

```bash
./build/node_emu -i udp -s /tmp/lovheler &
./build/node_tool -i udp set-id 2 9 && ./build/node_tool -i udp scan
make test-tool          # avtomatik: 49 yoxlama (scan, set, save, reboot, set-id, backup/restore,
                        # hərəkət, identifikasiya + --apply + Ctrl+C, proses yenidən başlayanda flash,
                        # reset-params), ~20 s
```

## İlk işə salma: addım-addım

Hər addım bir şeyi yoxlayır. Növbəti addıma yalnız əvvəlki keçəndə keçin.

**0. Hazırlıq**

- Laboratoriya qida blokunda cərəyan limiti qoyun: əvvəlcə 0.5 A, motor işləyəndə 2 A.
- Motor reduktordan və ya yükdən ayrı olsun. Tormozlu oynaqda yük dayaq üzərində olsun.
- CAN: iki ucda 120 Ω. Qida söndürülü halda CANH–CANL arası ~60 Ω ölçülməlidir.

**1. Firmware və açılış** (motor qidası lazımdır, motor qoşulmaya bilər)

```bash
make stm32 && openocd ... program build/stm32/dc/node_dc.elf verify reset exit
```

LED 1 Hz yanıb-sönməlidir. 0.5 Hz-də qalırsa: DC-də cərəyan sensoru, STEP-də TMC2209 (növbəti addım).

**2. CAN və diaqnostika**

```bash
node_tool -i can0 scan          # node default ID ilə görünməlidir (DC: 1, STEP: 5)
node_tool -i can0 info 1
```

Yoxlayın:

- `sistem` boş olmalıdır. Hər bayrağın izahı və səbəbi `info` çıxışında yazılır:
  - `HSE_FAIL`: kvars;
  - `ISENSE_FAIL`: cərəyan sensoru;
  - `DRV_COMM`: TMC UART xətti;
  - `CAN_SELFTEST`.
- `Vbus` multimetrlə ±2% daxilində olmalıdır. Uyğun gəlmirsə: `board.h`-da `VBUS_DIVIDER`.
- `temperatur` otaq temperaturu olmalıdır. "sensor qırıq" görünürsə: NTC və pull-up.
- `reset səbəbi`: POWER və ya PIN.
- `CAN xətaları` 0, `ISR yükü` < 80%.

**3. ID**

```bash
node_tool -i can0 set-id 1 3
```

Hər lövhəni ayrı-ayrılıqda qoşub ID verin, sonra hamısını bus-a qoşun. Eyni ID ilə iki node bus-u pozur.

**4. Encoderlər** (motor söndürülü, əl ilə fırladın)

```bash
node_tool -i can0 monitor 3 10
```

- Oynağı müsbət istiqamətdə fırladın: URDF oxu ətrafında, sağ əl qaydası ilə. `mövqe` artmalıdır.
  - Azalırsa: `set 3 motor_dir -1` (DC: motor encoderi) və ya STEP-də DIR.
  - Çıxış encoderi üçün: `get 3 out_raw` fırlatdıqca artmalıdır, artmırsa `set 3 out_dir -1`.
- Oynağı mexaniki sıfıra qoyun və `set 3 out_zero here` edin.
- `ENC_ERR` artmamalıdır. Artırsa: maqnitin sensordan məsafəsi (datasheet-dəki hava boşluğu daxilində) və mərkəzləmə.

**5. Motor modeli və limitlər**

```bash
node_tool -i can0 set 3 gear 100 motor_cpr 2000 r 2.0 l 1.0 kt 0.05 j_motor 1e-5 j_load 0.01
node_tool -i can0 set 3 i_trip 3 i_max 0.5 vel_max 20 acc_max 90 pos_min -90 pos_max 90
```

- Parametrlər motorun pasportundan götürülür. R, L, Kt, J, istiqamətlər və boşluq 7-ci addımda ölçülür.
- STEP-də: `motor_cpr 200 microsteps 16 gear ...`, `i_max` RMS cərəyandır.
- Gainlər avtomatik hesablanır.
- Ziddiyyətli dəyər rədd edilir və heç nəyi dəyişmir: `ERR_ARG`, PRESP faktiki dəyəri göstərir. Nümunələr: `i_max > i_trip`, `pos_min ≥ pos_max`.

**6. İlk hərəkət** (motor yüksüz)

```bash
node_tool -i can0 enable 3       # LED daim yanır
node_tool -i can0 move 3 5       # 5°
node_tool -i can0 monitor 3 3
node_tool -i can0 disable 3
```

Xəta çıxsa, `info 3` səbəbi və tövsiyəni göstərir:

- `FOLLOWING`: `i_max` azdır və ya istiqamət səhvdir;
- `CORR_LIMIT`: çıxış encoderi motorla razılaşmır (`out_dir`, `gear`);
- `OVERCURRENT`: R/L səhvdir və ya `bw_cur` çox yüksəkdir.

**7. Sistem identifikasiyası** (DC; oynaq yığılıb, yük qoşulub)

Pasport dəyərləri təxminidir, reduktorun sürtünməsi, yükün ətaləti və boşluq isə ümumiyyətlə məlum deyil.
Node bunları özü ölçür (~1.5 s, `firmware/mc_ident.c`):

```bash
node_tool -i can0 ident 3                  # ölç və konfiqurasiya ilə müqayisə et (heç nə dəyişmir)
node_tool -i can0 ident 3 --apply --save   # nəticələri yaz, flash-a saxla
```

- **Poza qravitasiyasız olmalıdır:** oynağın oxu şaquli və ya qol dayaqda. Qravitasiya sürtünmədən böyükdürsə
  oynaq düşür (`MOVED`, ident dayanır) və ya dişlər bir tərəfdə qalır (boşluq görünmür, Tg ölçülür).
- Oynaq başlanğıcdan ±15° hərəkət edir (`--travel 1..180`). Yol boyunca maneə olmasın; yol 1.5 qat keçilsə ident
  dayanır. Tormoz açılır, sonda yenidən bağlanır. Ctrl+C → DISABLE.
- Fazalar: cərəyan sensorunun ofseti (0 V) → L və R (cərəyan dalğalanması, rotor dayanıqlı) → 6 sabit sürət
  səviyyəsi (±0.4, −1.0, +1.0, −0.7 pay) → hesablama. Gərginlik avtomatikdir (Vbus/4, ≤ 6 V); `STEADY` çıxırsa
  `--volt 8` və ya `--travel 30`.
- **Ölçülür:** R, L, Kt (= Ke), J (motor valında: J_motor + J_load/N²), Coulomb və özlü sürtünmə, sabit yük,
  reduksiya, boşluq (+ elastik burulma), `motor_dir` / `out_dir`, körpünün ölü vaxtı + fırça düşküsü, sensorun
  qalıq ofseti. Simulyasiyada (8 ssenari × 12 təsadüfi toxum): R, L ±4%, Kt ±0.5%, J ±1.5%, Tc ±4%,
  reduksiya ±0.3%, boşluq ±1%.
- **`--apply` yazır:** `r`, `l`, `kt`; `j_load = (J − j_motor)·gear²` (rotorun pasport ətaləti saxlanılır);
  `motor_dir`, `out_dir` (dəyişsə `out_zero`-nu yenidən qoyun); `backlash` (≥ 0.05° görünübsə; kompensasiya
  aktivdirsə `bl_fric = Tc/Kt`). `gear` yalnız nominaldan 1%-dən çox fərqlənirsə: pasport nisbəti dəqiqdir
  (planetar reduktorlarda kəsr, məs. 3249/49), ölçmə isə ±0.3%-dir.
- **URDF istiqaməti ölçülə bilməz:** `motor_dir` yalnız encoderi motorla uzlaşdırır. `move 3 5` ilə oynağın
  URDF-in müsbət istiqamətində getdiyini yoxlayın; tərsdirsə motor naqillərini (M+/M−) dəyişib identi təkrarlayın.
- Sonra `info 3`: `ISR yükü` < 80%, `gecikmə` 0 (identin hesablaması ISR-in ən ağır anıdır).
- Uğursuzluqda çıxış səbəbi və nə etməli olduğunu yazır (`CURRENT`: tormoz/ilişmə, `ISENSE`: sensorun
  polaritəsi, `L`: körpü qoşulmayıb ...). Kodlar: [PROTOCOL.md](PROTOCOL.md#mesajlar).

**8. Tormoz** (yük altında)

1. Yükü dayaqdan götürün və `enable` edin.
2. `disable` edin: oynaq düşməməlidir. Motor 50 ms saxlayır, sonra tormoz tutur.
3. Düşürsə: tormozun real bağlanma vaxtına görə `set 3 brake_eng 100`.

**9. Saxla və yoxla**

```bash
node_tool -i can0 save 3 && node_tool -i can0 reboot 3
node_tool -i can0 info 3         # sistem: PARAMS_LOADED; reset səbəbi: SOFTWARE
node_tool -i can0 backup 3 j3.txt
```

**10. Master ilə** (ROS 2 / `master_demo`): [ROS2.md](ROS2.md). Master hər qoşulanda STATUS_DIV və EXTRAP-ı özü qoyur.

## Nə yoxlanılıb, nə real aparat tələb edir

| Hissə | Yoxlama | Real aparatda nə qalır |
|---|---|---|
| Motor nüvələri, backlash, can_node, node_sys, param_store | PC testləri (`make test`: 58 + 4123 + 67 + 127 + 71), bütün sistemin simulyasiyası, Gazebo | parametrlərin real motora uyğunlaşdırılması |
| İdentifikasiya (`mc_ident`, IDENT, `node_tool ident`) | `test_ident` 8 ssenari (səhv istiqamətlər, ağır yük, qravitasiya, ölü vaxt + səs-küy, çıxış encoderi yoxdur, kiçik yol, 25 kHz, xətalar), `test_bl` [11] CAN üzərindən, `make test-tool` [6b] | real motorun modeldən kənar effektləri (cogging, fırça kommutasiyası, temperaturla R), hesablamanın ISR vaxtı |
| Periferiya hesablamaları (CAN bit vaxtı, filtrlər, USART BRR, ADC JSQR) | `test_platform` [1], istinad dəyərləri ilə | — |
| AS5047P protokolu (boru kəməri, paritet, EF/ERRFL, DIAAGC) | `test_platform` [2], sensor modeli ilə | sensorun real cavab vaxtları |
| STEP paket planlayıcısı | `test_platform` [3] | TIM8 impulslarının osiloskopla ölçülməsi |
| TMC2209 çərçivələri, CRC8, cərəyan / MRES | `test_platform` [4] (məlum çərçivə `05 00 00 48`) | UART yarım-dupleks əks-sədası, IFCNT |
| Flash log, qida kəsilməsi | `test_platform` [5]: hər sözdə kəsilmə, 3903 hal | real flash vaxtları, BOR |
| Tormoz, qorumalar, SAVE/REBOOT, ID dəyişməsi | `test_platform` [6]–[7], `test_bl` [10], `make test-tool` (node_emu) | tormozun real vaxtları |
| Vektor cədvəli, linker xəritəsi, RAM funksiyaları | ELF yoxlandı: başlanğıc SP, Thumb biti, RAM kodunda flash-a çağırış yoxdur | — |
| Stek | statik analiz, ən pis hal 2360 B / 8 KB (DC: identifikasiyanın L hesablaması) | `STACK_FREE` ilə təsdiq |
| Registr səviyyəsində sürücülər (`drv/`, `port_*.c`) | kompilyasiya `-Werror`, cppcheck | **hamısı**: saat, TIM1 ölü vaxt (osiloskop), BKIN, ADC vaxtı, CAN, SPI, UART, flash |

Ən son sətir bu işin yeganə açıq hissəsidir. Registr kodu PC-də icra oluna bilmir: bu maşında ARM emulyatoru (QEMU, Renode) yoxdur, olsa belə STM32 periferiyalarını dəqiq modelləşdirmir. İlk real lövhədə 1–9-cu addımlar bunu yoxlayır. Hər addımın nə ölçdüyü və uğursuzluqda hara baxmaq lazım olduğu yuxarıda yazılıb, `node_tool info` də eyni izahları verir.
