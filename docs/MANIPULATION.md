# Dərinlik kamerası ilə götür-qoy (pick-and-place) və Lie qrupları ilə kinematika

Paket: `ros2_ws/src/robot_arm_manipulation`. Robot hərəkəti əvvəlki kimi bizim CAN protokolu ilə gedir
(ros2_control → `CanArmSystem` → node-lar). Bu paket onun üstünə "göz" və "beyin" əlavə edir.

```
world_sim  (səhnə + kamera)                     pick_place  (planlaşdırıcı)
  /joint_states ─► URDF FK ─► şüa izləmə ─►  /camera/depth/image_raw ─► RANSAC masa ─► klaster ─► qutu/silindr
  əşyalar, tutucu ilə təmas                                              │
                                                    Lie IK (SE(3)) ◄─────┘   tutma pozası
                                                    SE(3) geodeziki  ─► FollowJointTrajectory ─► arm_controller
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

Testlər (`test/test_kinematics.py`, 11 test):
- exp/log roundtrip, o cümlədən θ → 0 və θ → π;
- Adjoint eyniliyi;
- geodezikin sabit twist-i;
- PoE FK = URDF zəncir FK (300 təsadüfi poza, 1e-12);
- hər iki Yakobian sonlu fərqlərlə yoxlanır;
- tək başlanğıcdan IK ≥ 96%;
- iş sahəsi üzrə yuxarıdan tutma;
- eniş zamanı TCP-nin düz xətt üzrə getməsi.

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
ros2 launch robot_arm_manipulation pick_place.launch.py auto_start:=false     # yalnız səhnə və kamera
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

## Məhdudiyyətlər

- **İş zonası:** robotun bazasından 0.55–0.80 m. Yaxında və hündürdə J3 limiti (−45°) "dirsək yuxarı" həllini sıxır.
  Planlaşdırıcı hər iki IK ailəsini sınayır və limitə 3°-dən yaxın həlləri atır.
- **Toqquşma:** yoxlanan yalnız masa ilə məsafə, barmaq–əşya toqquşması və bütün yolda IK-dır. Qolun digər
  əşyalara dəyməsi yoxlanmır (MoveIt planning scene ilə əlavə oluna bilər).
- **Kamera:** ideal pinhole. Əks etdirən və şəffaf səthlər, kənar "uçan piksellər" və kalibrasiya xətası modelləşdirilməyib.
- **Fizika:** təmas kinematikdir: qüvvə, sürüşmə və devrilmə yoxdur.
