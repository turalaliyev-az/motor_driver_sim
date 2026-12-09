# Dərinlik kamerası ilə götür-qoy (pick-and-place) və Lie qrupları ilə kinematika

Paket: `ros2_ws/src/robot_arm_manipulation`. Robot hərəkəti əvvəlki kimi bizim CAN protokolu ilə gedir
(ros2_control → `CanArmSystem` → node-lar). Bu paket onun üstünə "göz" və "beyin" əlavə edir.

```
world_sim  (səhnə + iki kamera)                 pick_place  (planlaşdırıcı)
  /joint_states ─► URDF FK ─► şüa izləmə ─►  /camera/depth/image_raw ─► RANSAC masa ─► klaster ─► qutu/silindr
  /camera_arm/depth/image_raw (qol kamerası, eye-in-hand — çətin yerə yaxınlaşıb baxır)
  əşyalar, tutucu ilə təmas                                              │
                                                    Lie IK (SE(3)) ◄─────┘   tutma pozası
                                                    yanaşma variantları + toqquşma yoxlaması (collision.py)
                                                    SE(3) geodeziki / via-point ─► FollowJointTrajectory ─► arm_controller
                                                    tutucu           ─► FollowJointTrajectory ─► gripper_controller
                                                                                     │
                                                         CanArmSystem ─► CAN ─► node 1..6 (qol), node 7 (tutucu)
```

## Riyaziyyat: niyə Lie qrupları

Alətin pozası SE(3) qrupunun elementidir: fırlanma R ∈ SO(3) və mövqe p. Eyler bucaqları və ya
"mövqe + kvaternion" fərqi ilə işləmək singulyarlıq və qeyri-təbii interpolyasiya verir. Lie qrupunun
öz həndəsəsi isə hər şeyi bir dildə yazır.

| Anlayış | Düstur | Kodda |
|---|---|---|
| Twist (burulma) | ξ = (ω, v) ∈ se(3) | `lie.hat6`, `lie.vee6` |
| Eksponensial / loqarifm | exp: se(3) → SE(3) (Rodriges), log onun tərsi | `lie.exp_se3`, `lie.log_se3` |
| Adjoint | Ad_T ξ: twist-i bir çərçivədən digərinə keçirir | `lie.adjoint` |
| Kommutator (Lie mötərizəsi) | [ξ₁, ξ₂] = ad(ξ₁)ξ₂ = (ω₁×ω₂, ω₁×v₂ + v₁×ω₂) | `lie.ad`, `lie.bracket` |
| Sol / sağ Yakobian | exp(ξ+δ) ≈ exp(Jl δ)·exp(ξ) ≈ exp(ξ)·exp(Jr δ); Jl = Σ adⁿ/(n+1)! = Ad(e^ξ)·Jr | `lie.jl_se3`, `lie.jr_se3`, `*_inv` |
| BCH | log(e^a e^b) = a + b + ½[a,b] + 1/12([a,[a,b]] − [b,[a,b]]) − 1/24[b,[a,[a,b]]] + … | `lie.bch` |
| İrəli kinematika (PoE) | T(q) = e^[S₁]q₁ ⋯ e^[S₆]q₆ · M | `PoeChain.fk` |
| Fəza Yakobianı | Jsᵢ = Ad(e^[S₁]q₁ ⋯ e^[Sᵢ₋₁]qᵢ₋₁) Sᵢ | `PoeChain.fk_and_jacobian_space` |
| Gövdə Yakobianı | Jb = Ad(T⁻¹) Js | `PoeChain.fk_and_jacobian_body` |
| Tərs kinematika | Vb = log(T(q)⁻¹ T_hədəf), Δq = Jbᵀ(JbJbᵀ + λ²I)⁻¹ Vb | `PoeChain.ik` |
| "Düz xətt" qrupda | T(s) = T₀ · exp(s · log(T₀⁻¹ T₁)) | `lie.interp_se3`, `motion.cartesian_move` |

- **Vint oxları Sᵢ** URDF-dən avtomatik çıxarılır (q = 0-da hər oynağın oxu və ox üzərində nöqtə).
  URDF dəyişsə kod dəyişmir.
- **IK xətası** qrupdakı ən qısa "burulma"dır. Hədəfə yaxın Nyuton kvadratik yığılır: orta hesabla 4 iterasiya, ~1 ms.
- **Geodezik**: alət sabit body-twist ilə hərəkət edir, yəni vint hərəkəti. Fırlanma yoxdursa, bu düz xəttir
  (eniş və qalxma). Fırlanma varsa, TCP qövs çəkir: 39° fırlanma ilə 45 sm keçiddə qövs düz xətdən 39 mm meyl edir.
  `interp:=decoupled` ilə alternativ R³ × SO(3) seçilə bilər: mövqe düz xətt, oriyentasiya ayrıca geodezik.
- **Zaman miqyası**: 5-ci dərəcə polinom (sürət və təcil uclarda 0). Müddət Kartezian sürətdən və URDF oynaq
  limitlərindən (40%) hesablanır.

- **Kommutatorların sırası.** Qrup kommutativ deyil: exp(a)·exp(b) ≠ exp(a + b), fərqi ½[a, b] və daha yüksək
  kommutatorlar verir. `bch(b, a)` (səhv sıra) `log(e^a e^b)`-dən [a, b] qədər fərqlənir.
- **IK-da Yakobian düzəlişi lazım deyil.** Dəqiq Nyuton addımı Jl⁻¹(e)·Jb·Δq = e-dir, amma [e, e] = 0 olduğuna görə
  Jl(e)·e = e. Kvadrat Jb üçün bu, `Δq = Jb⁻¹ e` ilə eynidir.

Testlər (`test/test_kinematics.py`, 16 test):
- exp/log roundtrip, o cümlədən θ → 0 və θ → π;
- Adjoint eyniliyi, Ad(exp ξ) = exp(ad ξ);
- kommutator = matris kommutatoru, antisimmetriya, Yakobi eyniliyi;
- Jl = Σ adⁿ/(n+1)!, Jl·Jl⁻¹ = I, Jl = Ad·Jr, Yakobianlar sonlu fərqlərlə (Teylor sərhədi θ = 0.25 ətrafında da);
- BCH: xəta ε⁵ kimi azalır, səhv sıra ε² xətası verir;
- geodezikin sabit twist-i;
- PoE FK = URDF zəncir FK (300 təsadüfi poza, 1e-12);
- hər iki Yakobian sonlu fərqlərlə yoxlanır;
- tək başlanğıcdan IK ≥ 96%;
- iş sahəsi üzrə yuxarıdan tutma;
- eniş zamanı TCP-nin düz xətt üzrə getməsi.

## Firmware tərəfi: `firmware/kin` (C, float32)

Eyni riyaziyyat master üçün (ESP32-S3 və ya PC) portativ C-də, yalnız float ilədir (FPU double dəstəkləmir).

| Fayl | Nə var |
|---|---|
| `lie.{h,c}` | so(3)/se(3): hat, exp, log, Ad, ad, kommutator, Jl/Jr və tərsləri, BCH, geodezik, normallaşdırma |
| `kin.{h,c}` | PoE FK, fəza/gövdə Yakobianı, DLS, IK, Kartezian servo |
| `cart.{h,c}` | Master üçün Kartezian hərəkət: SE(3) geodezik + min-jerk vaxt profili, servo, dayanma, qorumalar |
| `arm_model.{h,c}` | Robotun vint oxları və limitləri. `tools/gen_kin_ref.py` URDF-dən yaradır (`make kin-ref`) |

Kartezian servo: hədəf T_d(t) gövdə twist-i V_d ilə hərəkət edir, e = log(T⁻¹T_d):

    V_b = Ad_E·V_d + Jl(e)·K·e   =>   ė = −K·e      (E = T⁻¹T_d, K = diag(k_rot, k_lin))
    q̇  = Jb⁺·V_b

`Jl(e)` və `Ad_E`-nin sırası düzgün olanda xəta hər komponentdə dəqiq eksponensial sönür.

**Kartezian rejim (`cart.c`).** Master hər stream dövründə (2 ms) `cart_step()` çağırır və `q`-nu adi STREAM ilə
göndərir: CAN protokolu və node-lar dəyişmir.
- Seqment: T_d(τ) = T₀·exp(s(τ)·ξ), ξ = log(T₀⁻¹T₁), s(τ) — min-jerk. Müddət alətin xətti/bucaq sürəti və
  təcili limitlərindən hesablanır.
- Hədəf əvvəlcə IK ilə yoxlanır: çatılmazdırsa rədd edilir (`CART_F_UNREACHABLE`).
- Oynaq sürəti `qd_max`-ı keçsə, istinad vaxtı yavaşıyır, yol isə eyni qalır (`CART_F_VEL_LIMIT`).
- Oynaq limitinə dirənsə (`CART_F_JOINT_LIMIT`) və ya alət yoldan 5 mm / 0.05 rad-dan çox çıxsa
  (`CART_F_TRACKING`, məsələn singulyarlıq), hərəkət dərhal dayanır.
- `cart_stop()`: yol üzrə sabit yavaşıma, sürət kəsilmir.
- `cart_move_rel()`: alət çərçivəsində nisbi hərəkət.

Komanda edilən q inteqrallanır, amma xəta hər dövrdə FK(q)-dən mütləq hesablanır, ona görə float xətası yığılmır.

```bash
make host
./build/node_emu -i udp &
./build/master_demo -i udp -c     # Kartezian proqram: host/cart_program.h

make cart-viewer                  # eyni proqram + qeyd (-o out) -> out/cart_viewer/index.html (brauzerdə açın)
```

`out/cart_viewer/index.html` — interaktiv oynadıcı: 3D qol ölçülən oynaq mövqeləri ilə hərəkət edir. Səhnədə ideal yol
(istinad T_d) və alət ucunun real izi görünür, xətanı 5× / 10× böyütmək olar. Oynadıcıda seqmentlər cədvəli, hər
oynağın komanda / ölçülən qrafiki və hər oynağın alət ucu xətasına payı da var. `sim/make_cart_viewer.py` əvvəlcə
yoxlayır ki, oynadıcının kinematikası `firmware/kin` modeli ilə üst-üstə düşür (≤ 1 µm).

Node-larda (STM32) Lie hesabı yoxdur: hər node bir oynağı idarə edir. Bu SO(2)-dir: qrup kommutativdir, kommutatorlar
sıfırdır və bucaq tam ədədli encoder sayğacı ilə itkisiz izlənir. Orada float Lie hesabı dəqiqliyi yalnız azaldardı.

`make test` (`sim/test_kin.c`) float32 C kodunu Python-un double nəticələri (`sim/kin_ref.h`) ilə müqayisə edir:

| Yoxlama | Nəticə |
|---|---|
| exp / log / Jl / Jl⁻¹, θ = 1e-7 … π − 1e-3 | ≤ 3.2e-7 |
| FK və gövdə Yakobianı (6 oynaq) | R 3.4e-7, p 0.29 µm, Jb 4.5e-7 |
| IK, 400 poza, başlanğıc həqiqi həll + 0.3 rad küy | 97.2% yığılır, orta 4.7 iterasiya |
| Servo, e(t)-nin e0·exp(−Kt)-dən maksimum fərqi: düzgün / Jl-siz / Ad_E⁻¹ ilə | 6.2e-7 / 2.3e-4 / 9.1e-4 |
| BCH 4-cü tərtib, \|ξ\| = 0.05: düzgün sıra / səhv sıra | 3.4e-9 / 2.5e-3 |
| `cart`: demo proqramı (9 seqment, 18.4 s), komanda edilən TCP-nin düz xətdən meyli | ≤ 3.4 µm (vint seqmentində istinaddan ≤ 15 µm) |
| `cart`: dayanma, rədd, sürət limiti, oynaq limiti, yoldan çıxma, nisbi hərəkət | hamısı keçir |
| Cortex-M4F | 9.4 KB flash, stek ≤ ~1.2 KB |

Real vaxtda, CAN (UDP) üzərindən, `node_emu` ilə (`master_demo -c`). TCP node-ların STATUS mövqelərindən FK ilə
hesablanır. Node-larda reduktor boşluğunun kompensasiyası ilə və onsuz (`node_emu -B`):

| Ölçü | Kompensasiya | Kompensasiyasız |
|---|---|---|
| Master-in payı: komanda edilən TCP-nin istinaddan fərqi | ≤ 16 µm | ≤ 16 µm |
| Ölçülən TCP, hərəkətdə (gecikmə çıxılıb) | rms 0.24–0.27 mm, maks 0.87–0.95 mm | rms 0.89 mm, maks 4.3 mm |
| İdeal yoldan meyl, hərəkətdə (düz xətt, nöqtə, vint əyrisi) | ≤ 0.95 mm | ≤ 4.0 mm |
| Dayanmada (seqment bitəndən 0.2–0.4 s sonra) | ≤ 0.48 mm, ≤ 0.07° | ≤ 0.43 mm, ≤ 0.07° |
| 1% çərçivə itkisi ilə (`node_emu -d 0.01`) | eyni səviyyə, proqram təmiz bitir | — |

Gazebo-da (kütlə, qravitasiya, elastiklik, açıq döngülü J5) **həqiqi** alət ucu ideal yoldan 1.6–1.8 mm meyl edir
(kompensasiyasız 3.5 mm). Bunun yarıdan çoxu J5-dəndir: onun çıxış encoderi yoxdur. Ətraflı: [../README.md](../README.md).

Ölçülən xətanın demək olar hamısı node-ların oynaq izləməsindəndir, riyaziyyatın payı mikrometrlərdir. Bütün
oynaqlar komandanı eyni 6 ms gecikmə ilə izləyir, bu yoldan çıxarmır. Kompensasiyasız yoldan çıxaran DC oynaqlardakı
0.5–0.6°-lik piklərdir: onların ~90%-i hərəkət istiqaməti dəyişəndən ~0.25 s sonra gəlir, motor 1°-lik reduktor
boşluğunu keçəndə. Bunu node-larda (`firmware/backlash.c`) öyrənən kompensasiya həll edir: oynaq pikləri
≤ 0.12°-yə enir. Alqoritm (yük nəzərə alınmaqla, çıxış encoderi ilə yoxlama, öyrənilən "saxla" həddi):
[../README.md](../README.md#reduktor-boşluğunun-kompensasiyası).

**Hesablama vaxtı** (`make bench`, valgrind ilə instruksiya sayı; MCU-da ölçülməyib, 1–2 dövr/instruksiya təxmini):

| Funksiya | Instruksiya | Cortex-M4F 168 MHz | ESP32-S3 240 MHz |
|---|---|---|---|
| `cart_step` (hər 2 ms) | ~16 000 | 0.1–0.2 ms (dövrün ≤ 10%-i) | 0.07–0.14 ms |
| `kin_ik` (`cart_move_to`-da bir dəfə) | ~48 000 | 0.3–0.6 ms | 0.2–0.4 ms |

**Float32 xətasız deyil.** Bir əməliyyatın xətası ~1e-7-dir. Bu, encoderin ayırdetməsindən (14 bit = 3.8e-4 rad)
min dəfələrlə kiçikdir. Amma fırlanmanı kiçik addımlarla toplayanda (R ← R·exp(ω·dt)) xəta yığılır:
10⁶ addımdan sonra (1 kHz-də 17 dəqiqə) bucaq xətası ~2–4e-3 rad olur. `lie_so3_normalize` ortoqonallığı
saxlayır, amma bu drifti aradan qaldırmır. Ona görə oriyentasiya hər dövrdə oynaq bucaqlarından FK ilə
mütləq hesablanır, inteqrallanmır. `kin_servo` və `cart` belə işləyir.

## Qavrayış (yalnız həndəsə)

1. **Kamera modeli:** pinhole, 640×480, HFOV 69.4° (RealSense D435). Küy σ = 1 mm + 1.5 mm·z², kvantlama 1 mm,
   0.3% boş piksel. Robotun özü də görüntüdədir (URDF vizualları).
2. **Ölçmə:** 5 kadrın piksel üzrə medianı götürülür, nöqtələr dünya çərçivəsinə keçirilir.
   Kameranın xarici kalibrasiyası URDF-dəndir.
3. **Masa:** RANSAC (4 mm), sonra SVD ilə dəqiqləşdirilir.
4. **Klasterləşdirmə:** müstəvidən 8 mm-dən yuxarıdakı nöqtələr k-d ağacı və qoşulu komponentlər ilə qruplaşdırılır.
5. **Əşyanın ölçüləri:** üst səthin hündürlüyü yuxarı zolağın medianı ilə ölçülür (maksimum küylə yuxarı sürüşür).
   Oriyentasiya 1–99% kvantil düzbucaqlısının sahəsini minimallaşdırmaqla tapılır (küyə davamlı). Forma
   qabarıq örtük sahəsinin düzbucaqlıya nisbətindən təyin olunur: ≈ 1 qutu, ≈ π/4 silindr.

## Tutucu: 7-ci CAN node

- **Mexanika:** step motor birbaşa T8 vintə bağlıdır (8 mm/dövr, sol və sağ yiv), iki barmaq simmetrik hərəkət edir.
  Node-un firmware-i dəyişməyib: o, sadəcə valın bucağını (cdeg) izləyir. Metrə çevirmə masterdə,
  `cdeg_per_unit = 4 500 000` (1 m = 125 dövr) ilə edilir. ROS-da `gripper_finger` barmağın yarım açılışıdır (m).
  İkinci barmaq URDF-də mimic oynaqdır.
- **Emulyator:** `node_emu -g` 7 node işlədir.
- **Sənaye tutucusu ilə fərq:** güc sensoru yoxdur. Planlaşdırıcı ölçülmüş endən 4 mm dar bağlayır. Simulyatorda əşya
  barmaqlar toxunanda bərkidilir, barmaqların ortasına çəkilir və qutunun üzü barmaqlara düzlənir.

## İşə salmaq

```bash
cd ros2_ws && colcon build && source install/setup.bash
ros2 launch robot_arm_manipulation pick_place.launch.py                       # RViz ilə, bir dəfə
ros2 launch robot_arm_manipulation pick_place.launch.py loop:=true            # dayanmadan təkrar (baxmaq üçün)
ros2 launch robot_arm_manipulation pick_place.launch.py interp:=decoupled     # başqa keçid növü
ros2 launch robot_arm_manipulation pick_place.launch.py auto_start:=false     # yalnız səhnə və kameralar
ros2 launch robot_arm_manipulation pick_place.launch.py scene:=hard           # çətin səhnə (divarlar + kənar)
ros2 launch robot_arm_manipulation pick_place.launch.py camera:=fixed         # qol kamerasını söndür
```

**ROS domain.** Launch bütün node-ları (RViz daxil) `ROS_DOMAIN_ID=77`-də işə salır. Səbəb: eyni maşındakı
başqa ROS sistemi (məs. rover) domain 0-da öz `/robot_description`, `/tf` (onda da `base_link` var) və
`/joint_states` mövzularını nəşr edir. Eyni domain-də RViz və `world_sim` səhv robotu görür. Bunu `world_sim`
və `pick_place` indi aşkar edir: "başqa robotundur" xəbərdarlığı verib həmin URDF-i nəzərə almırlar.

```bash
export ROS_DOMAIN_ID=77                     # başqa terminaldan baxmaq / əl ilə təkrar üçün
ros2 topic list
ros2 service call /scene/reset std_srvs/srv/Trigger && ros2 run robot_arm_manipulation pick_place
ros2 launch robot_arm_manipulation pick_place.launch.py domain_id:=""     # mövcud domain-də işlət
```

`robot_arm_bringup/arm.launch.py`-ni ayrıca işlədəndə də eyni toqquşma olur:
`ROS_DOMAIN_ID=77 ros2 launch robot_arm_bringup arm.launch.py`.

RViz-də aşağıdakılar görünür:
- robot;
- dərinlik buludu (`/camera/depth/points`);
- həqiqi əşyalar (`/scene/markers`);
- aşkarlanan qutular və klaster nöqtələri, planlaşdırılmış TCP yolu, barmaq oxu, qoyma yerləri (`/perception/markers`);
- dərinlik şəkli.

Səhnə `config/scene.yaml`-dadır (əşyalar, ölçülər, yerlər). Qoyma yerləri `pick_place` parametrləridir
(`place_x`, `place_y`, `place_yaw_deg`).

## Nəticə (UDP, RViz-siz, bu maşında)

Bir launch: 3 əşya (iki qutu, bir silindr), hər biri ayrı qoyma yerinə, sonda kamera ilə yoxlama. 81 s.

| Ölçü | Nəticə |
|---|---|
| Aşkarlama (ölçü xətası, həqiqətə görə) | mövqe ≤ 1.5 mm, ölçülər ≤ 3 mm, yaw ≤ 2° |
| Tutma və qoyma nöqtəsində TCP xətası (node-ların STATUS mövqelərindən FK) | 0.08–0.28 mm, ≤ 0.06° |
| Tutma: əşyanın barmaqlar arasında sürüşməsi | ≤ 1.3 mm, düzlənmə ≤ 0.8° |
| Yerləşdirmə, həqiqi poza (simulyator) | 0.2 / 0.3 / 1.2 mm, yaw 0.0° |
| Yerləşdirmə, kamera ilə ölçülən | 0.4 / 0.8 / 1.4 mm, yaw 1.4° |
| Barmaq toqquşması, ERROR, node TIMEOUT | 0, 0, 0 |
| Tutucu step motoru (açıq döngü): əmr və faktiki | hər hərəkətdən sonra ≤ 0.02 mm fərq |
| Qavrayış müddəti | 160–320 ms (5 kadr medianı daxil) |
| Kamera (numpy şüa izləmə, 1 nüvə) | 3.4 kadr/s, ~200 ms/kadr |

Yol boyu tapılan və düzəldilən iki problem:

1. **CPU və watchdog.** numpy-nin çox axınlı BLAS-ı 14 nüvəni tuturdu. controller_manager-in 500 Hz dövrü gecikdi
   və tutucu node-u TIMEOUT verdi. Həll:
   - Python node-larında BLAS 1 axına endirildi;
   - `/joint_states` 100 Hz-ə endirildi;
   - protokola `EXTRAP` parametri əlavə olundu: PC master watchdog-u 12 ms edir, ESP32 üçün default 6 ms qalır.
2. **Açıq döngülü step motorda addım itkisi.** PC master jitter-i ilə iki STREAM çərçivəsi eyni ms-də gələndə node
   ikinci seqmenti 2 ms-ə sıxırdı. Sürət bir anlıq iki qat artırdı: lazım olan moment 0.6 Nm, motorunku 0.4 Nm.
   Tutucu 1–1.7 mm itirirdi. Həll (`can_node.c`): tez gələn çərçivədə seqment əvvəlkinin qalan vaxtı qədər uzanır.
   Müntəzəm axında davranış dəyişmir: `make bus` nəticələri eynidir, yeni unit test əlavə olunub.

## Çətin yerlərdə götürmə: qol kamerası (eye-in-hand) + maneələrdən qaçan planlaşdırma

Paketə ikinci kamera əlavə olunub: **qol üzərində dərinlik kamerası** (eye-in-hand), alət flansına
(link_6) bərkidilir (`robot_arm_description/urdf/depth_camera_arm.xacro`). Sabit kamera (dayaqda)
bütün masanı görür; qol kamerası isə robotla birlikdə hərəkət edir və çətin yerə **yaxınlaşıb baxır**.

Niyə link_6: kamera alətlə sərt bağlıdır, ona görə `T_cam(q) = fk(q)·T_tool_cam` istənilən oynaq
vəziyyətində dəqiqdir (link_4-də olsaydı, J5/J6 kameranın pozasını dəyişərdi və model yalnız
J5=J6=0-da doğru qalardı).

### Fəal qavrayış dövrü (hər əşya üçün)

```
sabit kamera: geniş müşahidə -> aşkarlama (RANSAC masaya yaxın üfüqi müstəvilərlə məhdudlaşır:
             hündür divarların şaquli üzləri RANSAC-ı aldatmasın)
     ↓
BAXIŞ pozaları: qol kamerası hədəfə 0.30 m-dən yönəlir (kamera alətlə birlikdə hərəkət etdiyi
     üçün "tutucuya baxmaq" yox, "əşyaya yaxınlaşıb baxmaq"dır). Namizədlər: IK + masa/maneə
     klirensi + kamera-maneə klirensi + baxış xəttinin qolun ÖZÜ ilə bağlanmaması;
     MÜXTƏLİF azimutlardan (açıq tərəfə üstünlük: baza tərəfdən baxış adətən maneəsizdir).
     ↓
yaxın kadrlar (median) -> ROI aşkarlama -> dəqiq poza/ölçü (ölçü xətası ≤ 3 mm)
     ↓
plan yenidən qurulur: yanaşma variantları (üst / yan / əyili) × IK ailələri, hamısı
     toqquşma yoxlamasından keçir (collision.py, ehtiyat: link 10 mm, barmaq 4 mm)
     ↓
tut -> qaldır -> YOXLAMA (sabit kamera): tutma nöqtəsində əşya qalıbmı?
     (qalıbsa: burax, başqa variantla təkrar, 2 cəhd)
     ↓
keçid -> qoyma -> geri çəkilmə; sonda kamera ilə yerləşmə ölçülür
```

### Toqquşma modeli (`collision.py`)

- Qolun hər linki URDF `<collision>` primitivlərindən **kapsula** (silindr) və ya **OBB** (qutu)
  kimi qurulur; əşyalar (Detection) qutu/silindr; masa z ≥ 0 yarım-fəzası.
- Məsafələr analitik: kapsul–kapsul (Ericson seqment–seqment), kapsul–OBB (növbəli proyeksiya),
  qutu–qutu (künc/üz nümunələri), kapsul–müstəvi. Səthdən səthə: müsbət = boşluq, mənfi = girinti.
- `world_sim` həqiqəti: qol–əşya girintisi > 2 mm → TOQQUŞMA hadisəsi (AABB ön-süzgəci ilə 50 Hz-də
  hesablama render-i kilidləmir). Tutma anında hədəf əşyaya toxunma gözləniləndir — ən yaxın əşya
  yoxlamadan keçmir.

### Keçidlərin planlaşdırılması

Birbaşa SE(3) vint keçidi maneəyə dəyirsə, ardıcıl namizədlər sınanır (hamısı yol boyu
toqquşmasız olmalıdır, daşınan əşya da yoxlanır):

1. **vint keçid** (adi yol); 2. **oynaq fəzası** (IK həlləri arasında); 3. **yüksək dolanma** —
   hündürlük maneələrin ən hündüründən 12 sm yuxarı seçilir (qalxma oynaq fəzasında: iş zonasının
   kənarında düz Kartezian qalxma J3 limitinə dirənir); 4. **müşahidə pozası üzərindən**.
Yanaşma namizədləri cari pozadan tapılmırsa, **müşahidə pozası lövbər kimi** sınanır (refine-dən
sonra qol maneələrin yanında qala bilər).

### İş zonasının kənarı

- IK toxumları genişləndirilib: 5 həll ailəsi (dirsək yuxarı/aşağı, bilək çevrilmiş, uzanmış)
  × J1 azimutları × J6 bucaqları + deterministik təsadüfi toxumlar.
- Yanaşma variantları: **üstdən** (klassik), **yandan** (hündür əşyalar üçün; alçaq əşyada qolu
  masaya sıxır — klirens yoxlaması özü rədd edir), **əyili** (30°/45°, bazaya yaxın nöqtələr).
- Limit ehtiyatı < 3° həllər cərimələnir, < 1° qəbul olunmur.

### Çətin səhnə (`scene:=hard`)

`config/scene_hard.yaml`: qutu_cetin U-şəkilli divarların (0.14–0.28 m) arasında; arxa divar onu
sabit kameradan **demək olar ki, gizlədir** (yalnız 40×21 mm-lik parça görünür — ölçülər səhvdir);
qol kamerası açıq tərəfdən yaxınlaşıb 60×39×30 mm dəqiq ölçür və qoyma yerinə **yüksək dolanma** ilə
daşınır. silindr_yaxin (bazadan 0.55 m) daxili kənarı sınaqdan keçirir. Əlavə olaraq
`search_sweep:=true` sabit kamera heç nə görməsə masanı qol kamerası ilə süpürür.

Nəticə (UDP, RViz-siz, bu maşında, simulyator həqiqəti): qutu_cetin yerinə **0.5 mm**, silindr
**1.0 mm**, qutu_adi **0.5 mm** xəta ilə qoyulur; qol toqquşmaları 1, barmaq toqquşmaları 2.

## Məhdudiyyətlər

- **İş zonası:** robotun bazasından 0.55–0.80 m. Yaxında və hündürdə J3 limiti (−45°) "dirsək yuxarı" həllini sıxır.
  Planlaşdırıcı hər iki IK ailəsini sınayır və limitə 3°-dən yaxın həlləri atır.
- **Toqquşma:** qol linkləri kapsul/OBB kimi modellənir (`collision.py`) və bütün yol boyu maneələrə
  (digər əşyalar + masa) qarşı yoxlanır; barmaq–əşya toqquşması da var. Qolun ÖZ-özünə toqquşması
  yoxlanmır; maneə həndəsəsi aşkarlamanın verdiyi qədərdir (kamera görmədiyini bilmir).
- **Kamera:** ideal pinhole. Əks etdirən və şəffaf səthlər, kənar "uçan piksellər" və kalibrasiya xətası modelləşdirilməyib.
- **Fizika:** təmas kinematikdir: qüvvə, sürüşmə və devrilmə yoxdur.
