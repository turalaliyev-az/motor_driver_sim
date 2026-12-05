# ROS 2: robot qolu bizim CAN protokolu ilə

ROS 2 Jazzy, ros2_control, MoveIt 2, RViz. Simulyasiyada da, real robotda da eyni proqram işləyir.
Fərq yalnız CAN interfeysinin adındadır.

```
MoveIt 2 ──► JointTrajectoryController (500 Hz) ──► CanArmSystem (ros2_control plagini)
                                                       │  firmware/can/can_master.c (ESP32-dəki ilə eyni C kodu)
                                                       ▼
                                CAN: udp (test) │ vcan0 (virtual) │ can0 (USB-CAN adapter)
                                                       ▼
          node_emu: 6 virtual sürücü                   │   və ya real STM32 sürücülər
          (can_node + motor_ctrl / stepper_ctrl + motor fizikası, real vaxtda)
```

## Paketlər (`ros2_ws/src`)

| Paket | Nə edir |
|---|---|
| `robot_arm_description` | URDF: ölçülər və bucaq qaydası brauzer görüntüləyicisi ilə eynidir. ros2_control bloku da buradadır. |
| `robot_arm_can` | `CanArmSystem` plagini, `node_emu` (6 virtual node) və `master_demo` (ROS-suz master). Firmware kodu kopyalanmır, layihənin `firmware/` qovluğundan yığılır. |
| `robot_arm_bringup` | Kontrollerlər, MoveIt konfiqurasiyası, launch faylları, `demo_moves.py`. |
| `robot_arm_manipulation` | Lie qrupları ilə kinematika, dərinlik kamerası simulyatoru, qavrayış, pick-and-place. Ətraflı: [MANIPULATION.md](MANIPULATION.md). |

## Qurmaq

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## İşə salmaq

```bash
# 1) vcan olmadan, sudo lazım deyil (CAN çərçivələri 127.255.255.255:47100 UDP broadcast ilə gedir)
ros2 launch robot_arm_bringup arm.launch.py

# 2) Virtual CAN ilə (candump/cansniffer ilə bus-a baxmaq olur)
tools/can_up.sh vcan0
ros2 launch robot_arm_bringup arm.launch.py can_interface:=vcan0

# 3) Real robot: USB-CAN adapter, 1 Mbit/s, emulyator söndürülür
tools/can_up.sh can0
ros2 launch robot_arm_bringup arm.launch.py can_interface:=can0 emulator:=false

# Stress testi: hər virtual node qəbul etdiyi çərçivələrin 1%-ni atır
ros2 launch robot_arm_bringup arm.launch.py drop:=0.01
```

Digər arqumentlər: `rviz:=false`, `moveit:=false`, `use_mock:=true` (CAN-sız, yalnız proqramı yoxlamaq üçün).

RViz-də **MotionPlanning** panelindən qolun ucundakı markeri sürüşdürün və ya *Goal State: ready* seçin.
Sonra **Plan & Execute** basın. Trayektoriya 500 Hz STREAM kimi node-lara gedir.

## Demo və ölçmə

```bash
ros2 run robot_arm_bringup demo_moves.py          # brauzerdəki hərəkətlər, sonunda xəta cədvəli
ros2 run robot_arm_bringup demo_moves.py --loop   # dayanmadan, RViz-də baxmaq üçün
```

ROS-suz yoxlama (ESP32 master proqramı üçün də nümunədir):

```bash
make host
./build/node_emu -i udp &      # 6 virtual sürücü
./build/master_demo -i udp     # işə salma + hərəkətlər + watchdog yoxlaması
```

## Yoxlanmış nəticələr (bu maşında, UDP, RViz-siz)

| Sınaq | Nəticə |
|---|---|
| İşə salma (INFO → STATUS_DIV → ENABLE) | 6 node 26–30 ms-də hazır |
| `demo_moves.py`, itkisiz | dayanma ≤ 0.06°, hərəkətdə maks 0.83° (reduktor boşluğu keçiləndə), gecikmə 2–3 ms |
| `demo_moves.py`, `drop:=0.01` | təmiz bitdi, saxta timeout yoxdur; sürətli J6-da görünən xəta 3° (itən çərçivədə STATUS da gəlmir, ölçmə köhnə qalır) |
| MoveIt plan + icra | SUCCESS, oynaqlar hədəfə çatdı |
| Node FAULT verəndə | plagin ERROR qaytarır, ros2_control kontrollerləri söndürür, hər node-a QUICK_STOP |

Feedback node-ların STATUS-da bildirdiyi mövqedir (0.01° addım). J5 açıq döngüdür: o, valın deyil,
motorun mövqeyini bildirir. Ona görə master onun 0.26°-lik reduktor xətasını görmür.

## Bilinən məhdudiyyətlər

- **Real vaxt:** stream controller_manager dövrü ilə göndərilir. Firmware-in default watchdog-u 3 period (6 ms),
  ESP32 master üçün nəzərdə tutulub. Adi Linux nüvəsində controller_manager dövrü yük altında 3–6 ms gecikir
  (logda "Overrun detected"), ona görə plagin işə salınanda hər node-a `EXTRAP = 5` yazır, yəni watchdog
  12 ms olur (`extrap_periods` parametri, 1–20). Yenə də real robotda controller_manager-ə real vaxt prioriteti verilməlidir. Bunun üçün istifadəçini `realtime` qrupuna əlavə edin,
  `rtprio 99` qoyun, ən yaxşısı PREEMPT_RT və ya lowlatency nüvədir. Ətraflı: ros2_control sənədində "realtime".
- **UDP rejimi** eyni maşında bir sistem üçündür: eyni portda iki launch işləsə, iki master bir bus-a düşür.
  Lazım olsa: `can_interface:=udp:47101`.
- **Qravitasiya və real ətalət** hələ modeldə yoxdur. Bu, növbəti mərhələdir: bizim firmware-i
  Gazebo-nun içində işlədən plagin.
- RViz konfiqurasiyası sintaktik yoxlanıb, amma ekran olmadan vizual sınanmayıb.
