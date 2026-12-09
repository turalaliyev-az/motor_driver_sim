# 6 oynaqlı robot qolu: sürücü firmware-i, CAN protokolu, Lie kinematikası, ROS 2 və Gazebo rəqəmsal əkizi

Bu layihə 6 oynaqlı qolun (+ tutucu) bütün idarəetmə zəncirini əhatə edir: hər oynağın sürücü lövhəsi (STM32),
CAN protokolu, master-in kinematikası (ESP32-S3 və ya PC), ROS 2 / MoveIt inteqrasiyası və Gazebo-da fiziki model.
Real MCU olmadan da hər şey işləyir: firmware-in **eyni C kodu** PC-də motor fizikası ilə birlikdə işə düşür
(`node_emu`, Gazebo plagini). Real robota keçəndə dəyişən yalnız CAN interfeysinin adıdır.

```
                 MASTER (ESP32-S3 və ya PC)                                   NODE-LAR (hər oynaqda STM32)
 ┌───────────────────────────────────────────────┐                ┌──────────────────────────────────────────────┐
 │ master_demo -c   (ROS-suz, firmware/kin)      │                │ can_node: STREAM interpolyasiyası, watchdog  │
 │   cart.c: SE(3) geodezik + min-jerk + servo   │   CAN 1 Mbit   │ motor_ctrl (DC): cərəyan 20 kHz, sürət 5 kHz,│
 │   kin.c : PoE FK, Yakobian, IK  (float32)     │ ─────────────► │   mövqe 1 kHz, ikili döngü (motor + çıxış)   │
 │ və ya                                         │  STREAM 500 Hz │ stepper_ctrl: açıq / ikili döngü             │
 │ MoveIt 2 → ros2_control → CanArmSystem        │ ◄───────────── │ backlash.c: reduktor boşluğunun öyrənən      │
 │   (eyni can_master.c)                         │  STATUS 250 Hz │   kompensasiyası (yük nəzərə alınır)         │
 └───────────────────────────────────────────────┘                └──────────────────────────────────────────────┘
          CAN: udp (PC-də test) │ vcan0 │ can0 (USB-CAN)           Fiziki model: node_emu (sim/plant.c) və ya
                                                                    Gazebo (robot_arm_gazebo: kütlə, qravitasiya)
```

## Mündəricat

1. [Qovluqlar](#qovluqlar)
2. [Tez başlanğıc](#tez-başlanğıc)
3. [Node səviyyəsi: oynağın idarə olunması](#node-səviyyəsi-oynağın-idarə-olunması) (və [lövhə firmware-i](#lövhə-firmware-i-stm32f407))
4. [Reduktor boşluğunun kompensasiyası](#reduktor-boşluğunun-kompensasiyası)
5. [Master: Lie qrupları ilə kinematika və Kartezian hərəkət](#master-lie-qrupları-ilə-kinematika-və-kartezian-hərəkət)
6. [Gazebo rəqəmsal əkizi](#gazebo-rəqəmsal-əkizi)
7. [RViz-də nə görünür](#rviz-də-nə-görünür)
8. [Ölçmə və nəticələr](#ölçmə-və-nəticələr)
9. [Məhdudiyyətlər və açıq məsələlər](#məhdudiyyətlər-və-açıq-məsələlər)
10. [Ətraflı sənədlər](#ətraflı-sənədlər)

## Qovluqlar

| Qovluq | Məzmun |
|---|---|
| `firmware/` | Sürücü lövhəsinin portativ C kodu: `motor_ctrl` (DC), `stepper_ctrl`, `backlash`, `axis_*` (CAN ilə əlaqə), `node_sys` (tormoz, qorumalar, SAVE/REBOOT), `param_store` (flash), `stm32/` (STM32F407 lövhələri, registr səviyyəsində) |
| `firmware/can/` | CAN protokolu: `canproto` (kodlama), `can_node` (node tərəfi), `can_master` (master tərəfi) |
| `firmware/kin/` | Master-in kinematikası, float32: `lie` (SO(3)/SE(3)), `kin` (FK, Yakobian, IK, servo), `cart` (Kartezian hərəkət), `arm_model` |
| `host/` | PC proqramları: `node_emu` (virtual node-lar), `master_demo` (ROS-suz master), `node_tool` (lövhələrin quraşdırılması və diaqnostikası), `node_hw` (node = firmware + fizika), `canif` (udp/vcan/can) |
| `sim/` | Motor və reduktor modelləri (`plant.c`, `stepper_plant.c`), testlər (`test_can`, `test_kin`, `test_bl`, `test_platform`), brauzer oynadıcıları |
| `tools/` | `gz_truth_eval.py` (Gazebo-da həqiqi dəqiqlik), `gen_kin_ref.py`, `can_up.sh`, `bench_kin.py`, `stack_report.py` (STM32 stek analizi), `test_node_tool.sh` |
| `ros2_ws/src/` | ROS 2 paketləri: `robot_arm_description`, `robot_arm_can`, `robot_arm_bringup`, `robot_arm_manipulation`, `robot_arm_gazebo` |
| `docs/` | `PROTOCOL.md` (CAN), `EMBEDDED.md` (STM32 lövhələri, ilk işə salma), `ROS2.md`, `MANIPULATION.md` (Lie riyaziyyatı, Kartezian rejim, pick-and-place) |
| `out/` | Simulyasiya nəticələri və brauzer oynadıcıları (`out/cart_viewer/index.html`) |

## Tez başlanğıc

### ROS-suz (yalnız `gcc`, `python3`, `numpy`)

```bash
make test           # test_can (58), test_kin (4123), test_bl (67), test_platform (127), test_ident (71) — hamısı keçməlidir
make host           # build/node_emu, build/master_demo, build/node_tool
make test-tool      # node_tool-u node_emu-ya qarşı yoxlayır (49 yoxlama, ~20 s, real vaxt)
make arm            # firmware-i Cortex-M4F üçün yığır (arm-none-eabi-gcc), obyektlərin ölçüsünü göstərir
make stm32          # tam lövhə firmware-i: build/stm32/{dc,step}/node_*.{elf,hex} + stek analizi

# 6 virtual sürücü + Kartezian proqram (real vaxtda, CAN çərçivələri UDP ilə):
./build/node_emu -i udp &
./build/master_demo -i udp -c          # alət düz xətlər, fırlanma və vint hərəkəti ilə
kill %1

# eyni proqram + 3D oynadıcı:
make cart-viewer                       # -> out/cart_viewer/index.html (brauzerdə açın)

# müqayisə üçün: node-larda boşluq kompensasiyası söndürülmüş
./build/node_emu -i udp -B &
./build/master_demo -i udp -c
```

`make clean` işlətməyin: o, `out/` qovluğunu da silir (orada saxlanılan nəticələr var).

### ROS 2 Jazzy + Gazebo Harmonic

Lazım olan paketlər: `ros-jazzy-desktop`, `ros-jazzy-ros-gz` (Gazebo Harmonic, gz-sim 8), `ros-jazzy-moveit`,
`ros-jazzy-ros2-control`, `ros-jazzy-ros2-controllers`.

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# Gazebo (fizika) + RViz, Kartezian proqram dövrlə təkrarlanır:
ros2 launch robot_arm_gazebo gazebo.launch.py

# Müqayisə: node-larda boşluq kompensasiyası söndürülüb
ros2 launch robot_arm_gazebo gazebo.launch.py backlash_comp:=false

# MoveIt 2 + ros2_control (CAN üzərindən), node-lar Gazebo-da:
ros2 launch robot_arm_gazebo gazebo.launch.py master:=moveit

# Gazebo-suz (node_emu ilə, kütləsiz model):
ros2 launch robot_arm_bringup arm.launch.py
```

`gazebo.launch.py` arqumentləri:

| Arqument | Default | Mənası |
|---|---|---|
| `master` | `cart` | `cart`: `master_demo -c` (ROS-suz Kartezian master); `moveit`: ros2_control + MoveIt; `none`: öz master-inizi qoşun |
| `gui` | `true` | Gazebo GUI (`false` = yalnız server) |
| `rviz` | `true` | RViz monitoru |
| `can_interface` | `udp` | `udp`, `vcan0`, `can0` |
| `backlash_comp` | `true` | node-larda reduktor boşluğunun kompensasiyası |
| `gripper` | `true` | tutucu (CAN node 7) |
| `loop` | `true` | `master:=cart`: proqramı təkrarla (dövrlər arası 3 s) |
| `start_delay` | `6.0` | s: master-i Gazebo və qol modeli hazır olanadək gözlət |
| `magnify` | `20.0` | RViz: həqiqi alət ucunun yoldan meylini neçə dəfə böyütmək |

## Node səviyyəsi: oynağın idarə olunması

Hər oynaqda bir sürücü lövhəsi var. Qolda iki növ oynaq var:

| Oynaq | Motor | Əks-əlaqə | Reduktor | Boşluq |
|---|---|---|---|---|
| J1 baza, J2 çiyin, J3 dirsək, J4 bilək əyilməsi | DC, 100:1 | ikili: motor encoderi (2000 cpr) + çıxış encoderi (14 bit) | 100:1 | 1.0° |
| J5 bilək fırlanması | step, 5:1 | **açıq döngü** (yalnız addım sayı) | planetar 5:1 | 0.5° |
| J6 flans | step, 5:1 | ikili: addım + çıxış encoderi | planetar 5:1 | 0.5° |
| Tutucu (node 7) | step, T8 vint | açıq döngü | birbaşa | 0.2° (≈ 4 µm) |

### DC sürücü (`firmware/motor_ctrl.c`)

Kaskad idarəetmə, bir ISR-dən (20 kHz):

| Döngü | Tezlik | Bant | Qeyd |
|---|---|---|---|
| Cərəyan (PI) | 20 kHz | 1 kHz | duty limiti, cərəyan qoruması (`i_trip`) |
| Sürət (PI) | 5 kHz | 50 Hz | sürət encoder addımlarından PLL müşahidəçisi (300 Hz) ilə alınır |
| Mövqe (P + feedforward) | 1 kHz | 10 Hz | sürət feedforward-u setpoint-dən (+ boşluq ofsetinin sürəti) |
| Çıxış düzəlişi `corr` (I) | 1 kHz | 2 Hz | ikili döngü: yavaş, çıxış encoderinə görə |

**İkili döngü.** Sərt mövqe döngüsü **motor** encoderi ilə bağlanır (reduktor boşluğu və elastikliyi döngünün
içində deyil, ona görə dayanıqlıq problemi yoxdur). Çıxış valındakı encoder yalnız yavaş `corr` inteqratoruna
gedir: motorun hədəfi `sp + corr`-dur. Bu sxem dayanmada çıxış valını encoderin dəqiqliyinə (0.022°) gətirir,
amma `corr` yavaş olduğu üçün hərəkət istiqaməti dəyişəndə boşluğu ~0.25 s gecikmə ilə "görür". Bunu aşağıdakı
kompensasiya həll edir.

**Sürət döngüsündə anti-windup.** Cərəyan limitə (`i_max`) çatanda inteqrator yalnız çıxışı limitdən
uzaqlaşdıran istiqamətdə inteqrallayır (şərti inteqrasiya):

```c
const float u = m->kp_v * ew + m->vi;
if (!((u >= c->i_max && ew > 0) || (u <= -c->i_max && ew < 0)))
    m->vi = clampf(m->vi + m->ki_v * ew * m->ts_vel, c->i_max);
```

Bu olmadan ağır yük (qravitasiya) altında boşluq keçilərkən inteqrator yığılır və oynaq dayanmada boşluq
daxilində limit dövrünə (hunting) düşürdü.

**Qoruma:** izləmə xətası > 5° → FAULT, cərəyan > `i_trip` → FAULT, `corr` ≤ 5°, Vbus nəzarəti, mövqe limitləri.

### Step sürücü (`firmware/stepper_ctrl.c`)

Mikroaddım (1/16), trapezoid profil. Açıq döngüdə node yalnız addım sayından mövqeni bilir, ona görə master
J5-in reduktor xətasını görmür. İkili döngüdə (J6) çıxış encoderi eyni `corr` inteqratorunu yığır.

### CAN

STREAM 500 Hz (3 oynaq bir çərçivədə), STATUS hər 2-ci STREAM-ə cavab, watchdog 3 period. Bus yükü 28%.
Ətraflı: [docs/PROTOCOL.md](docs/PROTOCOL.md).

### Lövhə firmware-i (STM32F407)

`firmware/stm32/` yuxarıdakı nüvələri real lövhəyə bağlayır: HAL-sız, registr səviyyəsində, iki lövhə eyni
mənbədən (`make stm32`: DC — H-körpü + INA240 + iki encoder; STEP — TMC2209). Nüvə ilə `can_node` arasında
`node_sys` qatı var: tormoz ardıcıllığı (ENABLE-da tormoz açılandan sonra ACK, DISABLE-da motor yükü saxlayarkən
tormoz bağlanır), temperatur / Vbus / sürücü qorumaları, platforma parametrləri və parametrlərin flash-a yazılması
(A/B log, qida kəsilməsinə davamlı). Təhlükəsizlik: gate driver nFAULT aparatla körpünü söndürür (TIM1 BKIN),
IWDG 10 ms, hər fault istisnası güc çıxışlarını söndürüb PC-ni qeyd edir (`CRASH_PC`), reset səbəbi CAN-dan oxunur.

Virtual lövhələr (`node_emu`, Gazebo) eyni `node_sys` + `param_store` kodunu işlədir (flash RAM-da və ya `-s` ilə
faylda), ona görə servis aləti `node_tool` (scan, info, set, save, set-id, backup/restore, ident) real aparatdan
əvvəl uçdan-uca sınanır. Pin xəritəsi, açılış ardıcıllığı, təhlükəsizlik zənciri, ilk işə salma addımları və nəyin real
aparat tələb etdiyi: [docs/EMBEDDED.md](docs/EMBEDDED.md).

### Oynağın identifikasiyası (`firmware/mc_ident.c`)

Gainlər R, L, Kt, J-dən hesablanır, amma real oynaqda bunların yarısı məlum deyil: yükün ətaləti, reduktorun
sürtünməsi, boşluq, encoderin istiqaməti. DC node-u bunları **özü ölçür** (CAN komandası `IDENT`, ~1.5 s, oynaq
±15° hərəkət edir), nəticələr ID_* parametrlərindədir:

```bash
node_tool -i can0 ident 3                  # ölç və konfiqurasiya ilə müqayisə et
node_tool -i can0 ident 3 --apply --save   # r, l, kt, j_load, motor_dir, out_dir, backlash yaz + flash
```

| Faza | Nə edilir | Nə alınır |
|---|---|---|
| Ofset | 0 V, ≥ 50 ms, rotor tərpənməməlidir | cərəyan sensorunun qalıq sıfırı |
| L | ±V kvadrat dalğa (8 ISR yarımperiod), rotor dayanıqlı; sinxron ortalama, ZOH ilə dəqiq diskret model | L, R-in ilk təxmini |
| Səviyyələr | 6 sabit gərginlik (±0.4, −1.0, +1.0, −0.7 pay), hər biri sabit sürətə çatana qədər | elektrik: R, Ke(=Kt), ölü vaxt; mexanika: Tc, b, Tg (pəncərələrdən), J (keçidlərin impulsundan); reduksiya, boşluq, istiqamətlər (orta mövqelərdən) |

Hamısı ISR-in içində, portativ C-də (Cortex-M4F-də 9.1 KB). Sondakı hesablama beş ISR tikinə bölünüb ki, 50 µs-lik
büdcəni aşmasın (real lövhədə `ISR_LOAD` ilə təsdiqlənməlidir).
Simulyasiyada (8 ssenari: səhv istiqamətlər, ağır yük, qravitasiya, ölü vaxt + səs-küy, çıxış encoderi yoxdur,
3° yol, 25 kHz; hər biri 12 toxumla) ən pis xətalar: R, L ±4%, Kt ±0.5%, **J ±1.5%**, Tc ±4%, reduksiya ±0.3%,
boşluq ±1%. Səhvlər əvvəlcə tapılıb düzəldilib: məsələn sabit pəncərənin ilk alt-blokunda keçidin eksponensial
quyruğu qalırdı — J −3%, özlü sürtünmə 2.3× sürüşürdü; indi o alt-blok keçidə aid edilir və təcil orta
mövqelərin ikinci fərqindən alınır (encoder kvantına davamlı).

## Reduktor boşluğunun kompensasiyası

Kod: `firmware/backlash.{h,c}`. DC (`motor_ctrl.c`) və step (`stepper_ctrl.c`) sürücüləri eyni moduldan istifadə edir.
Test: `sim/test_bl.c` (`make test`).

### Problem

Reduktorda dişlilər arasında boşluq var (bizim modeldə DC oynaqlarda 1°, step-lərdə 0.5°). Motor istiqamətini
dəyişəndə dişlilər boşluğun o biri tərəfinə keçməlidir. Bu müddətdə motor fırlanır, çıxış valı isə yerində durur.
İkili döngüdə bu fərqi yavaş `corr` inteqratoru (2 Hz) yığmalıdır. Nəticədə hər dönüşdən ~0.25 s sonra
oynaqda boşluq qədər (0.5–0.6°) xəta piki yaranır. 0.5 m qolda 0.6° alət ucunda ~5 mm deməkdir. Ölçmələrdə
Kartezian hərəkətdə alət ucunu yoldan çıxaran piklərin ~90%-i məhz bu idi.

### Əsas fikir: istiqamətdən asılı ofset

Motorun hədəfinə hərəkət istiqamətindən asılı ofset əlavə olunur:

```
motor hədəfi = sp + corr + off,        off → side · b̂/2      (side = ±1: dişlilərin kontakt tərəfi)
```

- **Dönüşün aşkarlanması:** setpoint-in mövqeyindən, histerezislə (0.03°). Sürətin işarəsi yaramır, çünki STREAM
  0.01° addımla gəlir və interpolyasiya olunmuş sürət hər addımda ±5°/s sıçrayır.
- **Keçid forması:** `off` yeni tərəfə eksponensial yaxınlaşır (τ = 12 ms, sürət ≤ 60°/s): əvvəl sürətli,
  kontakta yaxın yavaş. Sabit sürətlə keçəndə motor tərəfi (gətirilmiş ətalət J_m·N² yükdən çox böyükdür)
  yükə zərbə ilə dəyir və yük boşluğun yarısı qədər irəli atılır.
- **Feedforward:** `off`-un sürəti sürət döngüsünə əlavə olunur, mövqe döngüsü onu "tutmağa" çalışmır.

### Boşluğun öyrənilməsi (b̂)

Pasportdakı boşluq dəqiq deyil və yeyilmə ilə artır. Çıxış encoderi olan oynaqlarda node b̂-ni işləyərkən
öyrənir. Oturmuş hərəkətdə motor tərəfinin ümumi ofseti `m = corr + off` d istiqamətində `c₀ + d·b/2`-dir
(b̂-dən asılı deyil). Ona görə iki ardıcıl dönüşdəki `m`-lərin fərqi boşluğun özüdür:

```
b_ölçülən = d · (m_indi − m_əvvəlki),       b̂ ← b̂ + g · (b_ölçülən − b̂),   g = 0.7
```

`m` dönüş anında yox, hərəkət zamanı ölçülür (dönüşdən 0.15 s sonra, setpoint ≥ 0.5°/s gedəndə): uzun
dayanmada yük sürtünmə ilə ilişib qalır. Testdə b̂ = 0.5° və 1.3° başlanğıcdan bir neçə dönüşdə ≈ 1.0°-yə yığılır.
Açıq döngüdə (J5) öyrənmə yoxdur, b̂ = konfiqurasiyadakı qiymət.

### Yükün nəzərə alınması: qravitasiya altında çevirməmək

Sadə kompensasiya hər dönüşdə `off`-u çevirir. Amma qravitasiya kimi daimi yük dişliləri **bir tərəfdə** saxlayır:
qol aşağı da, yuxarı da hərəkət etsə, kontakt həmişə "yuxarı tutan" tərəfdədir. Belə oynaqda `off`-u çevirmək yükü
boşluq qədər itələyir, yəni kompensasiya xətanı artırır. Kontakt tərəfini hərəkət istiqaməti yox, **ötürülən
momentin işarəsi** təyin edir. DC node motor cərəyanını ölçür. Bərabər hərəkətdə orta cərəyan:

```
ī = g + d · f + k_acc · ā          g — daimi yük (qravitasiya), f — sürtünmə, k_acc·ā — ətalət payı
```

Ətalət payı setpoint-in sürətindən hesablanıb çıxılır: `k_acc = (J_yük + J_m·N²) / (Kt·N)`. Dönüşdə:

| Addım | Düstur |
|---|---|
| Daimi yükün təxmini | `g = ī − d_köhnə · f̂` |
| Qərar | \|g\| > hədd → kontakt `sign(g)` tərəfində qalır, `off` dəyişmir ("saxla"); əks halda çevir |
| Sürtünmənin öyrənilməsi | ardıcıl iki intervaldan: `f̂ = d · (ī − ī_əvvəlki) / 2` (gain 0.5, `f̂ ≤ 3·f₀`) |
| b̂-nin öyrənilməsi | yalnız kontakt tərəfi **həqiqətən dəyişən** dönüşlərdə (qravitasiya altında b̂ 0-a getmir) |

Hədlər (`mc_backlash_setup`): `f₀ = 0.05·i_max`, `margin = 0.02·i_max`, `keep_margin = 0.15·i_max`.

### "Saxla" həddi: çıxış encoderinin sübutu ilə öyrənilir

Fiziki şərt sadədir: daimi yük **yük tərəfinin** sürtünməsindən böyükdürsə, dişlilər hərəkətin hər iki istiqamətində
yükün tərəfində qalır. Amma cərəyandan öyrənilən f̂ motorun öz sürtünməsini də ehtiva edir (o, dişlidən keçmir).
Məsələn, Gazebo-da bilək (J4): daimi yük g ≈ −0.3 A, f̂ ≈ 0.2–0.3 A, motorun öz sürtünməsi ≈ 0.1 A. Cərəyandan
"saxla" və ya "çevir" demək olmur. Ona görə:

- **Başlanğıc hədd ehtiyatlıdır:** `1.5·f̂ + keep_margin`. Bu səviyyədə "saxla" demək olar ki, həmişə doğrudur.
- **Aşağı hədd sübutla öyrənilir:** `keep_thr = 0.8·|g|`. Sübut üç yerdən gəlir:
  1. yoxlama çevirməni geri alıb və g yükün o tərəfə sıxdığını göstərir (aşağıda, hal (a));
  2. çevirmədən sonra `m` dəyişməyib, yəni dişlilər tərəf dəyişməyib. Bu, səhv çevirmədir: ağır yük motorun ardınca
     yavaş düşür və yoxlamaya gec çatır;
  3. ilk hərəkətdən əvvəl dayanmadakı cərəyan sürtünmə zolağından xeyli böyükdür (`> 2.5·f̂`).
- **Səhv saxlama aşkar edilir:** `m` boşluq qədər dəyişibsə, dişlilər keçib. Öyrənilmiş hədd silinir, ehtiyatlı
  həddə qayıdılır. Səhv saxlamanın qiyməti b-dir, səhv çevirmənin (yavaş başlanğıc + yoxlama ilə) isə ~0.1–0.2°.
  Ona görə alqoritm ehtiyatlı tərəfə meyillidir.
- **f̂ hələ yığılmayıbsa** g-nin xətası ~f̂ qədərdir, işarəsi dəyişə bilər. Öyrənilmiş hədd ondan aşağı olmur.

**Qeydin düzəldilməsi (relabel).** `m = corr + off` fiziki kəmiyyətdir. Qərar səhv çıxanda `side` və `off` həqiqi
kontakta uyğunlaşdırılır, `corr` isə elə dəyişdirilir ki, motorun hədəfi dəyişməsin. Əks halda `corr` gizli b daşıyar
və sonrakı bütün qərarlar tərs olar. Gazebo-da J4 məhz belə "tərs" qalırdı: hər dönüşdə çevirmə geri alınırdı.

### Yoxlama (probe): çıxış encoderi qərarı yoxlayır

Düzgün çevirmədə yük boşluq keçilənə qədər yerində durur, yəni setpoint-dən yalnız **geri qala** bilər. Dönüşdən
sonrakı 0.4 s ərzində yük hərəkət istiqamətində setpoint-i `probe_thr` (0.1·b̂, ən azı 4 encoder addımı) qədər
**qabaqlayırsa**, yük motorla birlikdə gedir. Qabaqlama dönüş anındakı fərqə nisbətən ölçülür: əvvəlki istiqamətdəki
izləmə gecikməsi yeni istiqamətdə "qabaqlama" kimi görünür, amma kontakt deyil. Yükün motorla birlikdə getməsinin
iki səbəbi var, onları daimi yükün işarəsi ayırd edir:

| Hal | Şərt | Mənası | Nə edilir |
|---|---|---|---|
| (a) | sign(g) = −d | yük motoru −d tərəfdən sıxır (qravitasiya), motor geri çəkildikcə yük onun ardınca düşür | `side = −d` (saxla), hədd öyrədilir |
| (b) | sign(g) = d (və ya ilk hərəkətdə yük yoxdur) | motor yükü itələyir: kontakt artıq d tərəfindədir, qeyd tərs idi | `side = d`, istinad dönüş anındakı vəziyyətə köçürülür |

Yoxlama yalnız boşluğun yavaş keçilən hissəsində aktivdir. Ondan sonra motor uzaq dişə dəyir və zərbə ağır yükü də
irəli atar (yalançı siqnal). b̂ həqiqi boşluqdan 2 dəfə böyük olsa da, bu hissədə motor hələ uzaq dişə çatmır.

### Yavaş başlanğıc və ilk hərəkət

- **Yavaş başlanğıc:** çevirmədə boşluğun ilk hissəsi 10°/s ilə keçilir. Səhv çevirmədə yük atılmır, yoxlama onu
  vaxtında tutur: qiyməti b əvəzinə ~probe_thr olur. Bu hissə adətən 25%-dir (~25 ms gecikmə). Daimi yük
  ölçüləndirsə (`|g| > hədd/4`), 50%-dir: ağır yük motorun ardınca yavaş düşür (3.5 Nm / 1.2 kg·m²: 0.1° ~35 ms-də).
  Çevirmələri ardıcıl iki dəfə təsdiqlənmiş və yükü kiçik oynaq (məs. baza) sürətli çevirir.
- **İlk hərəkət:** enable-dan sonra motorun istinadı çıxış valına bərabər götürülür, yəni `off = 0` boşluğun ortası
  yox, dişlilərin söykəndiyi yerdir. Dayanmadakı cərəyan sürtünmə zolağından (1.5·f̂) böyükdürsə, söykənmə tərəfini
  göstərir: istinad köçürülür (`off = s₀·b̂/2`, `corr -= off − köhnə`). Motorun hədəfi dəyişmir, heç nə tərpənmir.
  Cərəyan kiçikdirsə, ilk çevirməni yoxlama həll edir (yuxarıdakı (a)/(b)).

### CAN parametrləri

| Param | Ad | Vahid | Qeyd |
|---|---|---|---|
| `0x15` | `BACKLASH` | 0.01° | 0 = söndürülüb. Yazmaq yalnız söndürülmüş oynaqda. Oxumaq öyrənilən b̂-ni qaytarır |
| `0x16` | `BL_LEARN` | ‰ | öyrənmə əmsalı 0..1000 (çıxış encoderi lazımdır) |
| `0x1F` | `BL_FRIC` | mA | öyrənilmiş sürtünmə f̂ (oxu/yaz) |
| `0x41` | `BL_KEEP` | mA | öyrənilmiş "saxla" həddi (0 = hələ öyrənilməyib) |

Dördü də `SAVE` ilə flash-a yazılır: növbəti açılışda kompensasiya öyrənilmiş b̂, f̂ və hədlə "isti" başlayır.

Node-un default konfiqurasiyasında kompensasiya söndürülüb (`backlash = 0`): onu node konfiqurasiyası və ya
`CP_PAR_BACKLASH` yandırır. `node_emu` və Gazebo plagini reduktorun pasport qiymətini yazır (`-B` /
`backlash_comp:=false` söndürür).

## Master: Lie qrupları ilə kinematika və Kartezian hərəkət

Master alətin pozasını SE(3)-də hesablayır (`firmware/kin`, float32, ESP32-S3 və ya PC):

- **FK:** eksponensiallar hasili (PoE), T(q) = e^[S₁]q₁ ⋯ e^[S₆]q₆ · M. Vint oxları URDF-dən yaradılır (`make kin-ref`).
- **Yakobianlar:** fəza və gövdə Yakobianı Adjoint ilə; IK — DLS Nyuton, xəta `log(T⁻¹T_d)` (qrupdakı ən qısa burulma).
- **Kartezian seqment:** `T_d(τ) = T₀·exp(s(τ)·ξ)`, ξ = log(T₀⁻¹T₁), s(τ) min-jerk. Fırlanma yoxdursa, bu düz xəttir.
- **Servo:** `V_b = Ad_E·V_d + Jl(e)·K·e` → ė = −K·e dəqiq eksponensial sönür. `Jl(e)` və `Ad_E`-nin sırası
  (kommutatorlar) düzgün olmalıdır: `Jl`-siz xəta 370 dəfə, `Ad_E⁻¹` ilə 1500 dəfə böyükdür (test bunu yoxlayır).
- **Qorumalar:** çatılmaz hədəf rədd edilir, oynaq sürəti limitində istinad vaxtı yavaşıyır (yol eyni qalır),
  alət yoldan 5 mm-dən çox çıxsa hərəkət dayanır.
- Oriyentasiya inteqrallanmır: hər dövrdə oynaqlardan FK ilə mütləq hesablanır, float32 xətası yığılmır.

Node-lar (STM32) Lie hesabı aparmır: hər node bir oynağı idarə edir (SO(2), kommutativdir) və bucaq tam ədədli
encoder sayğacı ilə itkisiz izlənir. Riyaziyyat, testlər və hesablama vaxtı: [docs/MANIPULATION.md](docs/MANIPULATION.md).

## Gazebo rəqəmsal əkizi

Paket: `ros2_ws/src/robot_arm_gazebo`. `node_emu`-da hər oynağın yükü sabit ətalətdir: qravitasiya, oynaqların
qarşılıqlı təsiri (Koriolis, mərkəzdənqaçma), qolun konfiqurasiyasından asılı ətalət yoxdur. Gazebo bunları verir.
Plagin isə hər oynağa **eyni firmware kodunu** qoşur, yəni Gazebo-dakı qol real robotdakı kimi CAN-dan idarə olunur.

```
master_demo / MoveIt ──CAN (udp)──► CanNodes plagini (Gazebo-nun içində)
                                       hər oynaq: can_node + motor_ctrl/stepper_ctrl + backlash
                                                  + DC motor (R, L, Kt) + reduktor (boşluq, yay, sönüm)
                                                          │ moment            ▲ oynağın bucağı, sürəti
                                                          ▼                   │
                                    Gazebo (DART): kütlələr, ətalət, qravitasiya, oynaq sürtünməsi
                                                          │ həqiqi oynaq vəziyyəti, 250 Hz
                                                          ▼
                     ros_gz_bridge ──► /truth/joint_states ──► RViz, can_monitor, gz_truth_eval.py
```

### Birləşmə (`src/can_nodes_system.cpp`)

Hər Gazebo addımında (0.25 ms, 4 kHz):

1. CAN bus-dan gələn çərçivələr hər node-un növbəsinə yazılır (firmware onları 1 ms-lik tikində oxuyur).
2. Gazebo-dan oynağın bucağı və sürəti götürülür (çıxış valı).
3. `node_hw` 25 dəfə 10 µs-lik addım atır: firmware ISR (20 kHz) + motorun elektrik və mexanikası + reduktor.
   Bu müddətdə çıxış valının bucağı xətti ekstrapolyasiya olunur, reduktorun yükə momenti orta götürülür.
4. Orta moment oynağa qüvvə kimi verilir (`JointForceCmd`). Gazebo yükü növbəti addımda inteqrallayır.

Bu, açıq birləşmədir: dayanıqlıq üçün ω·h ≪ 1 olmalıdır (ω = √(k_reduktor / J_yük)). 0.25 ms-də ən sərt hal J6-dır
(ω·h ≈ 0.25). Addımı böyütmək və ya reduktoru sərtləşdirmək olmaz.

| Oynaq | i_max, A | J_yük (firmware üçün), kg·m² | k_reduktor, Nm/rad | c_reduktor, Nm·s/rad | Tormoz |
|---|---|---|---|---|---|
| J1 | 4 | 0.30 | 20000 | 6 | var |
| J2 | 8 | 1.00 | 20000 | 9 | var |
| J3 | 5 | 0.40 | 20000 | 6 | var |
| J4 | 3 | 0.02 | 5000 | 1 | var |
| J5 | default | default | 500 | 0.5 | yox (step) |
| J6 | default | default | 500 | 0.5 | yox (step) |

- `J_yük` yalnız firmware-in gücləndirmə əmsallarını hesablamaq üçün təxmindir. Gazebo-dakı həqiqi ətalət qolun
  pozasından asılı olaraq dəyişir.
- Oynaq sürtünməsi və sönümü URDF-dədir (`<dynamics>`, `robot_arm.xacro`): J1 1.0/0.5, J2 1.5/1.0, J3 1.0/0.5,
  J4 0.3/0.05, J5 0.1/0.01, J6 0.05/0.005 (Nm / Nm·s/rad). Sürtünməsiz ağır oynaq dayanmada boşluq daxilində
  rəqs edir. Real reduktorda bu sürtünmə var.
- **Tormoz:** DC sürücü söndürüləndə (`DISABLED`) motor valı tormozla tutulur. Yük reduktorun yayı və boşluğu
  üzərində asılır, qol yıxılmır (J2/J3 −0.53°, J4 +0.51° çökür: boşluğun yarısı + elastiklik).
  Qravitasiya momenti J2-də 12.9 Nm, J3-də 12.1 Nm-dir.
- **Tutucu** (node 7) plaginin daxili modelidir. Barmaqlar onun mövqeyinə kinematik qoyulur (T8 vint, 8 mm/dövr).
- Parametrləri SDF/URDF-də dəyişmək olar (`urdf/robot_arm_gz.urdf.xacro`):
  `<joint_2><i_max>8</i_max><j_load>1.0</j_load><k_gear>20000</k_gear><c_gear>9</c_gear></joint_2>`.
- Plagin hər 10 s terminala hesabat yazır: real vaxt əmsalı (RTF) və hər DC node üçün vəziyyət, öyrənilən b̂,
  `saxla` / `geri` (yoxlama) / `səhv` (m-in aşkar etdiyi səhv saxlama/çevirmə) sayları, `f̂`, son `g` və öyrənilmiş
  "saxla" həddi `h` (A).

Dünya (`worlds/arm.sdf`): DART, addım 0.25 ms, RTF 1. Plagin divar saatı ilə zaman möhürü qoyur, çünki CAN
master-i də divar saatı ilə işləyir. Gazebo real vaxtdan geri qalsa (RTF < 1), master üçün qol "yavaşıyır" və
xətalar artır. Bu maşında RTF 1.00 alınır.

## RViz-də nə görünür

`ros2 launch robot_arm_gazebo gazebo.launch.py` RViz-i `rviz/gazebo.rviz` ilə açır. Üç qol üst-üstədir:

| Model | Rəng | Mənbə | TF prefiksi |
|---|---|---|---|
| **Həqiqi (Gazebo)** | adi rənglər | fizika: kütlə, qravitasiya, boşluq, elastiklik | `truth/` |
| **Komanda** | boz, şəffaf | master-in CAN-a göndərdiyi STREAM (`can_monitor` dinləyir) | `cmd/` |
| **Ölçülən** | yaşıl, şəffaf (default söndürülüb) | node-ların STATUS-u: encoderlər | prefikssiz |

`can_monitor` bus-a heç nə yazmır, yalnız dinləyir. Alət ucunu master-in öz kodu ilə (`firmware/kin`) hesablayır və
`/arm_viz/markers`-ə yayımlayır:

- **izlər:** boz — komanda, mavi — həqiqi, yaşıl — ölçülən;
- **narıncı iz:** həqiqi alət ucunun ideal yoldan meyli `magnify` (20) dəfə böyüdülüb. Millimetrlik xətalar gözlə
  görünür, kompensasiyanı söndürüb (`backlash_comp:=false`) fərqə baxmaq olar;
- **qırmızı kürə:** həqiqi alət ucu;
- **mətn:** ideal yoldan meyl (cari və maks), komandadan izləmə xətası (gecikmə çıxılıb, rms), dayanma xətası, mm;
- `/arm_viz/tcp_error` (Float64MultiArray): eyni rəqəmlər qrafik üçün (`rqt_plot`).

`master:=moveit` rejimində ölçülən qol `ros2_control`-un `/joint_states`-idir. RViz-də MoveIt-in
MotionPlanning paneli də açılır: hədəfi sürüşdürün, **Plan & Execute** basın.

## Ölçmə və nəticələr

### Həqiqi dəqiqliyin ölçülməsi (`tools/gz_truth_eval.py`)

Master yalnız node-ların bildirdiyini görür. Açıq döngülü J5-in boşluğu, reduktorların elastikliyi və qravitasiya ilə
əyilmə ona görünmür. Gazebo isə qolun **həqiqi** vəziyyətini verir:

```bash
# terminal 1: Gazebo, master-siz (node-lar Gazebo-dadır və CAN-ı gözləyir)
ros2 launch robot_arm_gazebo gazebo.launch.py master:=none gui:=false

# terminal 2 (layihənin kökündə): həqiqi vəziyyəti yaz, proqramı icra et, qiymətləndir
gz topic -e -t /arm/truth/joint_state --json-output > truth.jsonl & rec=$!
mkdir -p out_gz && ./build/master_demo -i udp -c -o out_gz
kill $rec
python3 tools/gz_truth_eval.py truth.jsonl out_gz     # -> out_gz/truth_eval.json
```

Kompensasiyasız müqayisə üçün terminal 1-də `backlash_comp:=false` əlavə edin. Zaman uyğunlaşdırılması
avtomatikdir: həqiqi oynaqların komandaya ən yaxşı oturduğu sürüşmə axtarılır.

### Nəticələr: kompensasiya ilə və onsuz

**1. Tək oynaq, oflayn (`make test` → `test_bl` [1]–[8]).** Firmware + motor/reduktor modeli, 10 µs addım,
dönüşlü trayektoriya (12.6 s, 7 dönüş). Oynağın izləmə xətası, maks (rms):

| Hal | Kompensasiya | Kompensasiyasız |
|---|---|---|
| Yüngül oynaq (DC, ikili, qravitasiya yoxdur) | **0.121° (0.017°)** | 0.618° (0.118°) |
| Öyrənmə: b̂₀ = 0.5° / 1.3° (həqiqi 1.0°) | b̂ → 1.00°, 0.302° / 0.598° | — |
| Ağır üfüqi oynaq (0.2 kg·m², sürtünmə 1 Nm) | **0.240° (0.028°)**, dayanmada 0.006° | 0.629° (0.115°) |
| Güclü qravitasiya (1.2 kg·m², 20 Nm): dişlilər bir tərəfdə | 0.126° (4 dönüş "saxla") | 0.127° |
| Çiyin kimi (1.0 kg·m², 8.5 Nm, həddə yaxın) | 0.077° (0.014°): hədd dayanmadakı cərəyandan | 0.048° (0.012°) |
| Bilək kimi (0.02 kg·m², 0.5 Nm, motorun sürtünməsi səviyyəsində) | 0.204° (0.013°): 2 geri alma, sonra "saxla" | 0.026° (0.007°) |
| Səhv öyrənilmiş hədd (süni): səhv saxlama aşkar edilir, hədd silinir | 0.535° (0.049°) | 0.625° (0.118°) |
| Step, açıq döngü (0.5°) | **0.067° (0.021°)** | 0.313° (0.250°) |
| CAN parametrləri `node_hw` üzərindən | yazmaq/oxumaq, öyrənilən b̂ oxunur | — |

Qravitasiyalı oynaqlarda kompensasiyanın işi "zərər verməməkdir": dişlilər onsuz da bir tərəfdədir. Zəif qravitasiyada
hədd öyrənilənə qədər 1–2 çevirmə səhv olur (aşağıda, məhdudiyyətlər).

**2. Real vaxtda, `node_emu` + `master_demo -c` (9 seqment, 22 s).** Ölçülən alət ucu (node-ların STATUS-undan FK):

| | Kompensasiya | Kompensasiyasız (`-B`) |
|---|---|---|
| İzləmə rms | **0.24–0.27 mm** | 0.89 mm |
| İzləmə maks | **0.87–0.95 mm** | 4.27 mm |
| İdeal yoldan maks meyl | **0.81–0.95 mm** | 3.80–4.03 mm |
| Dayanmada maks | 0.43–0.48 mm / 0.07° | 0.43 mm / 0.07° |
| Oynaq izləməsi, maks J1 / J2 / J3 / J4 | 0.11° / 0.11° / 0.12° / 0.11° | 0.57° / 0.62° / 0.62° / 0.64° |
| J5 / J6 | 0.02° / 0.21° | 0.05° / 0.27° |

Dayanmada fərq yoxdur: orada ikili döngünün `corr` inteqratoru boşluğu onsuz da düzəldir. Kompensasiya
hərəkətdə, dönüşlərdən sonrakı ~0.25 s-lik pikləri aradan qaldırır.

**3. Gazebo, HƏQİQİ alət ucu (`gz_truth_eval.py`)**: qravitasiya, real ətalət, elastiklik, açıq döngülü J5 daxil.
Hər variant 3 dəfə işlədilib (aralıq göstərilir):

| | Kompensasiya | Kompensasiyasız |
|---|---|---|
| İdeal yoldan maks meyl | **1.57–1.80 mm** | 3.50–3.55 mm |
| Eyni, J5 ideal olsaydı (J5 komanda ilə əvəzlənib) | **0.67–0.90 mm** | 3.0 mm |
| İzləmə maks | **2.09–2.59 mm** | 4.77–4.90 mm |
| İzləmə rms | **0.72–0.76 mm** | 0.86–0.91 mm |
| Oynaqların həqiqi maks xətası J1 / J2 / J3 | **0.17–0.21°** / 0.16–0.20° / 0.17° | 0.52–0.53° / 0.15–0.23° / 0.14–0.23° |
| J4 / J5 / J6 | 0.18–0.20° / 0.58–0.59° / 0.31–0.39° | 0.16–0.26° / 0.49–0.51° / 0.32–0.36° |

Şərh:

- **Yoldan meyl 2 dəfə azalır** (3.5 → 1.6–1.8 mm). Qalan xətanın yarıdan çoxu açıq döngülü J5-dəndir: J5 ideal
  olsaydı, 0.7–0.9 mm qalardı. Kompensasiyasız isə J5 ideal olsa da 3.0 mm qalır.
- **J1 (baza)**: 0.52° → 0.17–0.21°. Qravitasiyası yoxdur, boşluq hər dönüşdə tam keçilir.
- **J2/J3 (çiyin, dirsək)**: qravitasiya dişliləri bir tərəfdə saxlayır, hər dönüşdə "saxla" (2–3 dəfə). Hədd
  dayanmadakı cərəyandan başladılır (`h` = 1.6–1.9 A). Xəta kompensasiyasızla eynidir, yəni kompensasiya zərər vermir.
  Sadə kompensasiya bu oynaqlarda yükü hər dönüşdə 1° itələyərdi.
- **J4 (bilək)**: daimi yük (−0.3 A) motorun öz sürtünməsi səviyyəsindədir. İlk hərəkətdə yoxlama (b) halını tapır
  (kontakt artıq hərəkət tərəfindədir), ilk dönüşdə (a) halını tapır və həddi öyrənir (0.24 A). Sonra "saxla".
  Nəticə kompensasiyasızla eynidir (0.18–0.20°). Bu düzəlişlərdən əvvəl J4 0.43° idi: qeyd tərs qalırdı.
- **J5** açıq döngüdür: həqiqi xətası (0.5–0.6°) nə master-ə, nə node-a görünür. Kompensasiya pasport qiyməti ilə
  işləyir, yoxlama da, öyrənmə də yoxdur. Qravitasiya altında sarkaç kimi davranır, kompensasiya onu bir az pisləşdirir.
- **İzləmə rms** Gazebo-da qaçışdan qaçışa ±0.2 mm dəyişir: PC real vaxt sistemi deyil, master-in divar saatı ilə
  Gazebo-nun simulyasiya saatı arasında gecikmə üzür. Yoldan meyl zamandan asılı deyil, ona görə əsas ölçü odur.
- Həqiqi xəta (Gazebo) ölçülən xətadan (`node_emu`) böyükdür: elastiklik, qravitasiya ilə əyilmə və J5
  encoderlərə görünmür. Real robotda gözlənilən dəqiqlik Gazebo rəqəmlərinə yaxındır.

**Bütün testlər:** `make test` → `test_can` 58, `test_kin` 4123, `test_bl` 67, `test_platform` 127, `test_ident` 71
keçir; `make test-tool` 49. `make arm` (Cortex-M4F) yığılır, `backlash.o` 3.4 KB, `mc_ident.o` 9.1 KB flash.
`make stm32` iki lövhənin tam firmware-ini `-Werror` ilə yığır (DC 34.8 KB, STEP 24.3 KB), stekin ən pis halı
2360 B / 8 KB; `make stm32-check`
(cppcheck) təmizdir. `colcon build` beş paketin hamısını yığır.

## Məhdudiyyətlər və açıq məsələlər

- **Zəif qravitasiyada öyrənmə qiyməti.** Daimi yük sürtünmə ilə müqayisə olunanda (bilək; ağır oynaqda 2–7.5 Nm)
  "saxla" həddi yoxlama ilə öyrənilənə qədər 1–2 çevirmə səhv olur. Hər biri 0.2–0.5° pik verir (oflayn:
  1.2 kg·m², 5 Nm: 0.29° / kompensasiyasız 0.04°; 0.4 kg·m², 2 Nm: 0.48° / 0.06°). Öyrənilən hədd enable/disable
  dövründə saxlanılır və `BL_KEEP` / `BL_FRIC` parametrləri ilə `SAVE` edilərsə enerji kəsiləndə də qalır;
  yeni lövhədə isə bu qiymət ilk çevirmələrdə öyrənilir.
- **Səhv saxlama yoxlanmır, sonradan aşkar edilir.** Ağır yük cərəyan həddində də geri qalır, ona görə "saxla"
  qərarını dönüş anında yoxlamaq olmur. Səhv saxlama `m` ilə növbəti dönüşdə aşkar edilir: bir dəfə b qədər pik.
- **b̂₀ çox böyük verilsə** (məs. 1.6°, həqiqi 1.0°), ilk dönüşlərdə kompensasiya yükü itələyir. Öyrənmə bunu bir
  neçə dönüşdə düzəldir. Pasport qiymətini aşağı tərəfdən vermək təhlükəsizdir.
- **Açıq döngülü J5:** çıxış encoderi olmadan b̂ öyrənilmir, qərarlar yoxlanmır, xəta master-ə görünmür. Gazebo-da
  qalan xətanın yarıdan çoxu buradandır. Ən yaxşı həll J5-ə 14 bitlik çıxış encoderi qoymaqdır (J6 kimi).
- **Gazebo birləşməsi açıqdır:** addım 0.25 ms-dən böyük olmamalıdır, reduktor sərtliyini artırmaq olmaz
  (dayanıqlıq). Gazebo real vaxtda işləməlidir (RTF ≈ 1). Zəif maşında GUI-ni söndürün (`gui:=false`).
- **DART mimic qoşulmasını dəstəkləmir:** Gazebo tutucunun ikinci barmağı üçün xəta yazır. Zərərsizdir: plagin
  hər iki barmağı özü qoyur.
- **`master:=moveit`**: başlanğıcda bir dəfə "no 'ros2_control' tag" xəbərdarlığı görünə bilər. Kontrollerlər
  aktivləşəndən sonra yox olur.
- **Fizika modeli:** motorun istilik modeli, encoderin qeyri-xəttiliyi, CAN bit xətaları və reduktorun
  burulma histerezisi modeldə yoxdur. Real MCU-da işləmə vaxtı (ISR yükü) ölçülməyib, yalnız instruksiya sayı
  ilə təxmin edilib; firmware onu özü ölçür (`ISR_LOAD`, `node_tool info`).
- **Registr səviyyəsindəki kod real lövhədə sınanmayıb:** `firmware/stm32/drv/` və `app/port_*.c` kompilyasiya
  olunur, cppcheck və stek analizindən keçir, saf hissələri (bit vaxtı, AS5047P, TMC2209, step planlayıcısı, flash
  log) PC-də test olunub, amma saat, PWM ölü vaxtı, BKIN, ADC vaxtı, CAN, SPI, UART və flash yazısı yalnız real
  aparatda təsdiqlənə bilər. Bunun üçün addım-addım siyahı: [docs/EMBEDDED.md](docs/EMBEDDED.md#i̇lk-işə-salma-addım-addım).
- **İdentifikasiya qravitasiyasız pozada aparılmalıdır.** Qravitasiya sürtünmədən böyükdürsə oynaq düşür (`MOVED`,
  ident dayanır) və ya dişlər bir tərəfdə qalır (boşluq görünmür). Çıxış encoderi olmayan oynaqda reduksiya və
  boşluq ölçülmür, boşluq keçidi yalnız cərəyan pilləsindən tanınır. URDF-in müsbət istiqaməti ölçülə bilməz
  (yalnız encoderin motorla uzlaşması): `move` ilə yoxlanır. Sürtünmə modeli Coulomb + özlüdür; cogging, Stribeck
  və temperaturla R-in dəyişməsi real motorda əlavə xəta verəcək.
- **UDP rejimi** eyni maşında bir sistem üçündür. Eyni portda iki launch (və ya unudulmuş `node_emu`) bir bus-a
  düşür və nəticələri pozur. Lazım olsa `can_interface:=udp:47101`.
- RViz və Gazebo GUI konfiqurasiyaları ekransız (headless) yoxlanıb: mövzular, TF-lər və markerlər yayımlanır,
  amma ekran görüntüsü yoxlanmayıb.

## Ətraflı sənədlər

- [docs/PROTOCOL.md](docs/PROTOCOL.md): CAN protokolu, mesajlar, parametrlər, etibarlılıq qaydaları, bus yükü.
- [docs/EMBEDDED.md](docs/EMBEDDED.md): STM32 lövhələri: qatlar, prioritetlər, pinlər və aparat tələbləri, açılış,
  təhlükəsizlik zənciri, flash, diaqnostika, `node_tool`, ilk işə salma addımları.
- [docs/ROS2.md](docs/ROS2.md): ROS 2 paketləri, launch faylları, ros2_control, MoveIt, Gazebo.
- [docs/MANIPULATION.md](docs/MANIPULATION.md): Lie qrupları, Yakobianlar, BCH, Kartezian rejim, qavrayış, pick-and-place.
- Kodun özündə hər modulun başında (məs. `firmware/backlash.h`, `can_nodes_system.cpp`) alqoritm izah olunub.
