"""Dərinlik kameraları ilə əşyanı götür və başqa yerə qoy — çətin yerlər daxil.

İki kamera: sabit (eye-to-hand, dayaqda) — bütün masanın qlobal görünüşü; qol üzərində (eye-in-hand,
biləkdə) — robotun çətin yerə yaxınlaşıb yaxından baxması üçün. Dövr (hər əşya üçün):

  1. müşahidə pozası -> sabit kameranın N kadrının medianı -> detect_objects
  2. çətin hədəf üçün BAXIŞ pozaları: qol kamerası hədəfə yaxınlaşır, yaxın kadrlardan dəqiq poza/ölçü
     (sabit kamera görməsə də — axtarış süpürgəsi ilə tapılır)
  3. tutma planı (hamısı icradan ƏVVƏL yoxlanır — IK, oynaq limitləri, masa, MANEƏLƏRƏ toqquşma):
       yanaşma variantları: üstdən / yandan / əyili; keçid: SE(3) vint və ya via-point dolanması
  4. icra -> YOXLAMA: qol kamerası tutucuya baxır, əşya barmaqlardadır? (yoxdursa başqa variantla təkrar)
  5. qoyma -> yenidən müşahidə, yerləşmə kamera ilə ölçülür (və simulyatorun həqiqəti ilə).

Kinematika tamamilə Lie qrupları üzərindədir (kinematics.py): PoE FK, gövdə Yakobianı,
log(T⁻¹T_hədəf) ilə Nyuton IK; keçidlər SE(3) geodezikləri T₀·exp(s·log(T₀⁻¹T₁)).
Toqquşma: collision.py — qol linkləri kapsul/OBB kimi, əşyalar qutu/silindr, məsafələr analitik.
"""
import os

# numpy-nin çox axınlı BLAS-ı boş yerə bütün nüvələri tutur və controller_manager-in 500 Hz dövrünü
# gecikdirir (CAN stream watchdog-u). Bu node-lara bir axın kifayətdir. numpy-dən ƏVVƏL olmalıdır.
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")

import json  # noqa: E402
import threading
import time
import warnings
from dataclasses import dataclass, field

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Point
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import ColorRGBA, Header, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

from . import collision, motion
from .collision import Box, Capsule, arm_geoms, carried_geom, obstacles_from_dets
from .kinematics import PoeChain, UrdfModel, missing_links
from .lie import exp_so3, inv_se3, log_so3, make_T, pose_error
from .perception import PerceptionConfig, detect_objects
from .raycast import CameraIntrinsics
from .world_sim import OPT_FRAME, OPT_FRAME_ARM, pose_msg

DEG = np.pi / 180.0

# Masa ehtiyatları (link növünə görə): qol linkləri səthə 15 mm-dən yaxın olmasın; alət ucu 3 mm;
# barmaqlar 6 mm-ə qədər girə bilər (köhnə clearance_ok-un davranışı: qısa əşyada barmaq ucları
# masaya bir az girir və simulyator bunu yoxlamırdı — davranış dəyişməsin deyə saxlanır).
TABLE_MARGIN = {"link": 0.015, "tool": 0.003, "finger": -0.006}


def tool_pose(p, approach, finger):
    """Alətin SE(3) pozası: X = yanaşma (approach) oxu, Z = barmaq oxu, Y = cross(Z, X)."""
    xt = np.asarray(approach, float)
    zt = np.asarray(finger, float)
    xt = xt / np.linalg.norm(xt)
    zt = zt - (zt @ xt) * xt
    zt = zt / np.linalg.norm(zt)
    return make_T(np.column_stack([xt, np.cross(zt, xt), zt]), np.asarray(p, float))


def tool_down(p, z_yaw):
    """Alət X aşağı, alət Z (barmaq oxu) üfüqi, azimutu z_yaw."""
    return tool_pose(p, [0.0, 0.0, -1.0], [np.cos(z_yaw), np.sin(z_yaw), 0.0])


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def wrap_half(a):
    return (a + np.pi / 2) % np.pi - np.pi / 2


class PlanError(RuntimeError):
    pass


@dataclass
class Pending:
    """Götürülməyi gözləyən hədəf: aşkarlama + uğursuz cəhdlər (variantlar xatırlanır)."""
    det: object
    attempts: int = 0
    failed: list = field(default_factory=list)


class PickPlace(Node):
    def __init__(self):
        super().__init__("pick_place")
        dp = self.declare_parameter
        dp("observe_deg", [0.0, 40.0, 0.0, -40.0, 0.0, 0.0])
        dp("place_x", [0.50, 0.61, 0.72])
        dp("place_y", [0.38, 0.38, 0.38])
        dp("place_yaw_deg", 0.0)
        dp("place_region_y", 0.31)     # bu y-dən yuxarıdakı əşyalar artıq yerləşdirilib
        dp("n_frames", 5)
        dp("v_transit", 0.25)          # m/s
        dp("v_approach", 0.08)         # m/s
        dp("vel_scale", 0.4)           # URDF oynaq sürət limitlərinin payı
        dp("interp", "screw")          # screw (SE(3)) | decoupled (R³×SO(3))
        dp("max_cycles", 6)
        dp("auto_start", True)
        dp("start_delay", 3.0)         # s: RViz açılsın deyə
        dp("loop", False)              # bitəndə səhnəni bərpa et və yenidən başla
        # çətin yerlər üçün: qol kamerası, yanaşma variantları, toqquşma ehtiyatları
        dp("look_dist", 0.30)          # qol kamerasının hədəfə baxış məsafəsi (m). 0.45-də alət
                                       # iş zonasından çıxır (TCP = hədəf + məsafə + kamera ofseti)
        dp("look_els", [0.55, 0.85])   # baxış hündürlük bucaqları (rad)
        dp("n_look_az", 4)             # azimut variantlarının sayı
        dp("margin_link", 0.010)       # qol linklərinin maneələrə ehtiyatı (m)
        dp("margin_finger", 0.004)     # barmaqların maneələrə ehtiyatı (m)
        dp("max_grasp_retries", 2)     # tutma uğursuz olarsa başqa variantla cəhd sayı
        dp("verify", True)             # qol kamerası ilə tutmanı yoxla
        dp("search_sweep", False)      # sabit kamera boş qayıdırsa masa süpürgəsi
        dp("sweep_dx", 0.15)
        dp("sweep_dy", 0.20)
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.q_obs = np.radians(gp("observe_deg"))
        self.slots = [np.array([x, y]) for x, y in zip(gp("place_x"), gp("place_y"))]
        self.slot_yaw = gp("place_yaw_deg") * DEG
        self.place_region_y = gp("place_region_y")
        self.n_frames = int(gp("n_frames"))
        self.v_transit, self.v_approach = gp("v_transit"), gp("v_approach")
        self.vel_scale = gp("vel_scale")
        self.interp = gp("interp")
        self.max_cycles = int(gp("max_cycles"))
        self.auto_start = bool(gp("auto_start"))
        self.start_delay = float(gp("start_delay"))
        self.loop = bool(gp("loop"))
        self.look_dist = gp("look_dist")
        self.look_els = list(gp("look_els"))
        self.n_look_az = int(gp("n_look_az"))
        self.margin_link = gp("margin_link")
        self.margin_finger = gp("margin_finger")
        self.max_grasp_retries = int(gp("max_grasp_retries"))
        self.verify = bool(gp("verify"))
        self.search_sweep = bool(gp("search_sweep"))
        self.sweep_dx, self.sweep_dy = gp("sweep_dx"), gp("sweep_dy")

        self.lock = threading.Lock()
        self.model = self.chain = None
        self.q = {}
        self.frames = {"fixed": [], "arm": []}   # (qəbul vaxtı, dərinlik m)
        self.intr = {"fixed": None, "arm": None}
        self.truth = None
        self.log_lines = []
        self.last_dets = []
        self.T_opt = None          # sabit kameranın dünya pozası
        self.T_tool_cam = None     # tool0 -> qol kamerası (sabit, URDF-dən)
        self.has_arm_cam = False

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/robot_description", self.on_description, latched)
        self.create_subscription(JointState, "/joint_states", self.on_joints, 20)
        self.create_subscription(Image, "/camera/depth/image_raw", self.on_depth, 3)
        self.create_subscription(CameraInfo, "/camera/depth/camera_info", self.on_info, 3)
        self.create_subscription(Image, "/camera_arm/depth/image_raw", self.on_depth, 3)
        self.create_subscription(CameraInfo, "/camera_arm/depth/camera_info", self.on_info, 3)
        self.create_subscription(String, "/scene/objects_truth", self.on_truth, 3)
        self.pub_markers = self.create_publisher(MarkerArray, "/perception/markers", 5)
        self.reset_cli = self.create_client(Trigger, "/scene/reset")
        self.arm = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.grip = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")

    # ---------------- ROS girişləri ----------------
    def on_description(self, msg):
        model = UrdfModel(msg.data)
        miss = missing_links(model)
        if miss:
            self.get_logger().warn(f"/robot_description başqa robotundur (yoxdur: {', '.join(miss)}) — nəzərə alınmır")
            return
        with self.lock:
            self.model = model
            self.chain = PoeChain(model, "base_link", "tool0")
            self.T_opt = model.link_poses({})[OPT_FRAME]
            if OPT_FRAME_ARM in model.links:
                p0 = model.link_poses({})
                self.T_tool_cam = inv_se3(p0["tool0"]) @ p0[OPT_FRAME_ARM]
                self.has_arm_cam = True
            else:
                self.has_arm_cam = False
                self.get_logger().warn("qol üzərində kamera URDF-də yoxdur (camera_arm:=false?) — "
                                       "yaxın baxış və yoxlama söndürülür")
        self.get_logger().info("Vint oxları (q = 0, dünya çərçivəsi, Sᵢ = (ω, v)):")
        for name, S in zip(self.chain.names, self.chain.S):
            self.get_logger().info(f"  {name}: ω = {np.round(S[:3], 3)}  v = {np.round(S[3:], 3)}")

    def on_joints(self, msg):
        with self.lock:
            self.q.update(zip(msg.name, msg.position))

    def on_depth(self, msg):
        if msg.encoding != "16UC1":
            return
        cam = "arm" if msg.header.frame_id == OPT_FRAME_ARM else "fixed"
        d = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width).astype(np.float64) / 1000.0
        with self.lock:
            self.frames[cam].append((time.monotonic(), d))
            self.frames[cam] = self.frames[cam][-12:]

    def on_info(self, msg):
        cam = "arm" if msg.header.frame_id == OPT_FRAME_ARM else "fixed"
        if self.intr[cam] is None:
            fx = msg.k[0]
            hfov = 2 * np.degrees(np.arctan(msg.width / 2.0 / fx))
            self.intr[cam] = CameraIntrinsics(msg.width, msg.height, hfov)

    def on_truth(self, msg):
        self.truth = json.loads(msg.data)

    # ---------------- köməkçilər ----------------
    def say(self, text):
        self.get_logger().info(text)
        self.log_lines.append(text)

    def arm_q(self):
        with self.lock:
            return np.array([self.q.get(n, 0.0) for n in self.chain.names])

    def finger(self):
        with self.lock:
            return float(self.q.get("gripper_finger", 0.0))

    def q_full(self):
        with self.lock:
            return dict(self.q)

    def cam_pose_now(self):
        with self.lock:
            return self.model.link_poses(self.q)[OPT_FRAME_ARM]

    def wait_ready(self, timeout=60.0):
        t0 = time.monotonic()
        while rclpy.ok() and time.monotonic() - t0 < timeout:
            with self.lock:
                ok = self.chain is not None and "joint_6" in self.q and "gripper_finger" in self.q
            if ok and self.intr["fixed"] is not None and self.frames["fixed"]:
                break
            time.sleep(0.1)
        else:
            raise RuntimeError("robot_description / joint_states / kamera gəlmədi")
        for c, n in ((self.arm, "arm_controller"), (self.grip, "gripper_controller")):
            if not c.wait_for_server(timeout_sec=30.0):
                raise RuntimeError(f"{n} tapılmadı")

    # ---------------- toqquşma ----------------
    def arm_geoms_now(self, q=None, g=None):
        """Cari (və ya verilmiş) oynaq vəziyyətində qolun həndəsələri."""
        dd = self.q_full()
        if q is not None:
            dd.update(q)
        if g is not None:
            dd["gripper_finger"] = g
        with self.lock:
            poses = self.model.link_poses(dd)
        return arm_geoms(self.model, poses)

    def clearance_at(self, q, obstacles, g=None, carried=None):
        """Masa + maneələr nəzərə alınmaqla ən pis ehtiyat; >= 0 demək hamısı keçir.

        q: {oynaq: dəyər}; g: barmaq açılışı (None = cari); carried: (det, T_grasp) — daşınan əşya.
        """
        geoms = self.arm_geoms_now(q=q, g=g)
        if carried is not None:
            T_tool = self.chain.fk(np.array([q.get(n, 0.0) for n in self.chain.names]))
            geoms.append(("daşınan", carried_geom(carried[0], carried[1], T_tool).geom))
        worst = np.inf
        for name, gm in geoms:
            # base_link masaya bərkidilib (alt səthi masadadır), daşınan əşya isə tutulma anında
            # masanın ÜZƏRİNDƏDİR — onlara masa ehtiyatı tətbiq olunmur (barmaqlar onsuz da məhdudlaşdırır)
            if name not in ("base_link", "daşınan") and isinstance(gm, Capsule):
                if name.startswith("finger"):
                    tm = TABLE_MARGIN["finger"]
                elif name == "tool0":
                    tm = TABLE_MARGIN["tool"]
                else:
                    tm = TABLE_MARGIN["link"]
                worst = min(worst, collision.capsule_plane_dist(gm) - tm)
            for o in obstacles:
                m = self.margin_finger if name.startswith("finger") else self.margin_link
                worst = min(worst, collision.geom_dist(gm, o.geom) - m)
        return float(worst)

    def seg_free(self, seg, obstacles, g=None, carried=None, step=2):
        for row in seg.q[::step]:
            q = dict(zip(self.chain.names, row))
            if self.clearance_at(q, obstacles, g=g, carried=carried) < 0.0:
                return False
        return True

    # ---------------- IK ----------------
    def seeds_for(self, p, q_ref):
        """IK başlanğıcları: cari vəziyyət + həll ailələri (dirsək yuxarı/aşağı, bilək çevrilmiş,
        uzanmış qol) × J1 azimutları × J6 bucaqları + iş zonasının kənarı üçün təsadüfi toxumlar.
        Təsadüf toxumla sabitlənib (deterministik)."""
        az = np.arctan2(p[1], p[0])
        s = [q_ref, self.q_obs]
        families = (
            np.radians([0, -55, -34, -89, 0, 0]),    # dirsək yuxarı (klassik)
            np.radians([0, -55, -30, 95, 180, 0]),   # bilək çevrilmiş (bazaya yaxın nöqtələr)
            np.radians([0, -20, 0, -70, 0, 0]),      # uzanmış qol (uzaq nöqtələr)
            np.radians([0, -75, 30, 60, 0, 0]),      # dirsək aşağı, hündür
            np.radians([0, -35, -70, -100, 0, 0]),   # dirsək aşağı, dərin
        )
        for base in families:
            for j1 in (az, az + 0.3, az - 0.3):
                for j6 in (0.0, np.pi / 2, -np.pi / 2):
                    b = base.copy()
                    b[0], b[5] = j1, j6
                    s.append(b)
        rng = np.random.default_rng(1234 + int(round(az * 100)) % 10000)
        lo = np.maximum(self.chain.lower, -np.pi)
        hi = np.minimum(self.chain.upper, np.pi)
        for _ in range(12):
            b = rng.uniform(lo, hi)
            b[0] = az + rng.uniform(-0.5, 0.5)
            s.append(b)
        return s

    def solutions(self, T, q_ref, obstacles=None, g=None):
        """Bütün başlanğıclardan fərqli IK həlləri (masa və maneələrdən azad), q_ref-ə yaxınlığa görə."""
        obstacles = [] if obstacles is None else obstacles
        out = []
        for s0 in self.seeds_for(T[:3, 3], q_ref):
            q, ok, _ = self.chain.ik(T, s0)
            if not ok:
                continue
            if all(np.max(np.abs(q - o)) > 1e-3 for o in out):
                qd = dict(zip(self.chain.names, q))
                if self.clearance_at(qd, obstacles, g=g) < 0.0:
                    continue
                out.append(q)
        out.sort(key=lambda q: float(np.max(np.abs(q - q_ref))))
        return out

    def solve(self, T, q_ref, label, obstacles=None):
        sols = self.solutions(T, q_ref, obstacles)
        if not sols:
            raise PlanError(f"{label}: IK həlli yoxdur (və ya maneəyə/masaya çox yaxındır)")
        return sols[0]

    def limit_margin(self, q):
        """J1–J4 üçün ən yaxın oynaq limitinə qədər məsafə (rad)."""
        lo, hi = self.chain.lower[:4], self.chain.upper[:4]
        return float(np.min(np.minimum(q[:4] - lo, hi - q[:4])))

    # ---------------- qavrayış (iki kamera) ----------------
    def observe(self, cam="fixed", center=None, radius=None, n_frames=None):
        """Bir kameranın təzə kadrlarının medianı -> detect_objects. center/radius: nəticəni ROI-yə məhdudlaşdır."""
        n = n_frames or self.n_frames
        t_req = time.monotonic() + 0.3  # dayandıqdan sonra kadrlar
        while rclpy.ok():
            with self.lock:
                fresh = [d for t, d in self.frames[cam] if t > t_req]
            if len(fresh) >= n:
                break
            time.sleep(0.05)
        stack = np.stack(fresh[-n:])
        stack[stack == 0] = np.nan
        with np.errstate(all="ignore"), warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)  # bəzi piksellər bütün kadrlarda boşdur
            med = np.nanmedian(stack, axis=0)
        depth = np.nan_to_num(med, nan=0.0)
        T_opt = self.T_opt if cam == "fixed" else self.cam_pose_now()
        t0 = time.monotonic()
        dets, info = detect_objects(depth, self.intr[cam], T_opt, PerceptionConfig())
        dt = 1e3 * (time.monotonic() - t0)
        if center is not None and radius is not None:
            dets = [d for d in dets if np.linalg.norm(d.center - center) < radius]
        name = "sabit" if cam == "fixed" else "qol"
        n_valid = int(np.count_nonzero(depth))
        med_z = float(np.median(depth[depth > 0])) if n_valid else 0.0
        msg = (f"{name} kamera: {n} kadr medianı ({n_valid} etibarlı piksel, medyan {med_z:.2f} m, "
               f"ROI-də {info.get('n_roi', '?')}/{info.get('n_valid', '?')} nöqtə)")
        if cam == "arm":
            msg += f", kamera ({T_opt[0, 3]:.2f}, {T_opt[1, 3]:.2f}, {T_opt[2, 3]:.2f})"
        if info.get("plane_n") is not None:
            msg += (f"; masa hündürlük {-info['plane_d'] * 1e3:+.1f} mm, rms {info['plane_rms'] * 1e3:.1f} mm")
        self.say(msg + f"; {len(dets)} əşya (ROI daxilində), {dt:.0f} ms")
        for k, d in enumerate(dets):
            self.say(f"  [{k}] {d.describe()}")
        return dets, info

    def look_candidates(self, target, q0, dist=None, els=None, n_az=None, obstacles=None, carried=None):
        """Qol kamerasının optik Z oxu hədəfə yönələn, toqquşmasız IK həlləri (xərcə görə).

        Kamera pozası: mövqe = hədəf + dir(el, az)·dist, Z = hədəfə; alət hədəfi = T_cam · T_tool_cam⁻¹.
        """
        dist = dist or self.look_dist
        els = els or self.look_els
        n_az = n_az or self.n_look_az
        obstacles = [] if obstacles is None else obstacles
        out = []
        for el in els:
            for k in range(n_az):
                az = 2 * np.pi * k / n_az
                pos = np.asarray(target, float) + np.array([np.cos(az) * np.cos(el),
                                                            np.sin(az) * np.cos(el), np.sin(el)]) * dist
                Z = np.asarray(target, float) - pos
                nrm = np.linalg.norm(Z)
                if nrm < 1e-6:
                    continue
                Z /= nrm
                X = np.cross(Z, [0.0, 0.0, 1.0])   # optik çərçivə: Z irəli, X sağa, Y aşağı
                if np.linalg.norm(X) < 1e-6:
                    X = np.array([1.0, 0.0, 0.0])  # düz aşağı baxanda
                X /= np.linalg.norm(X)
                Y = np.cross(Z, X)
                T_cam = make_T(np.column_stack([X, Y, Z]), pos)
                T_tool = T_cam @ inv_se3(self.T_tool_cam)
                # kamera maneənin İÇİNDƏ olmasın (qolun yoxlaması kameranı görmür — onun toqquşma həndəsəsi yoxdur)
                if any(collision.geom_dist(Capsule(pos, pos, 0.0), o.geom) < 0.03 for o in obstacles):
                    continue
                for q in self.solutions(T_tool, q0, obstacles):
                    qd = dict(zip(self.chain.names, q))
                    # baxış xətti qolun ÖZÜ ilə bağlanmasın (alət kameranın qarşısında olmasın).
                    # 3 sm kifayətdir: barmaqlar kadrın kənarında görünə bilər, mərkəz boş qalır.
                    geoms = self.arm_geoms_now(q=qd, g=0.03)
                    sight = Capsule(pos, np.asarray(target, float), 0.0)
                    if any(collision.geom_dist(sight, g) < 0.03 for _, g in geoms):
                        continue
                    if carried is not None and self.clearance_at(qd, obstacles, carried=carried) < 0.0:
                        continue
                    cost = float(np.max(np.abs(q - q0))) + 0.5 * max(0.0, 0.35 - pos[2])
                    out.append((cost, q, pos))
        out.sort(key=lambda x: x[0])
        return out

    def refine(self, det, q0, obstacles):
        """Qol kamerası ilə yaxından baxıb əşyanın pozasını dəqiqləşdirir (4 cəhdə qədər).
        Namizədlər MÜXTƏLİF azimutlardan seçilir: bir tərəfdən divar bağlıdırsa, o biri tərəfdən
        baxış əşyanı görür. Alınmasa köhnə aşkarlama qayıdır. Qaytarır: (det, cəhdlərin sayı)."""
        if not self.has_arm_cam:
            return det, 0
        target = det.center
        cands = self.look_candidates(target, q0, obstacles=obstacles)
        # açıq tərəfə üstünlük: robotun bazası tərəfdən baxış adətən maneəsizdir (divarlar
        # əşyanın ARXASINDA olur). Əvvəl baxış azimutunun baza tərəfə yaxınlığına, sonra xərcə görə.
        az_base = np.arctan2(-target[1], -target[0])
        cands.sort(key=lambda c: (abs(wrap(np.arctan2(c[2][1] - target[1], c[2][0] - target[0]) - az_base)), c[0]))
        seen, ordered = set(), []
        for c in cands:
            az_key = int(round(np.arctan2(c[2][1] - target[1], c[2][0] - target[0]) / (np.pi / 4))) % 8
            if az_key not in seen:
                seen.add(az_key)
                ordered.append(c)
            if len(ordered) >= 4:
                break
        for cost, q_look, pos in ordered:
            seg = motion.joint_move(self.chain, self.arm_q(), q_look, "yaxın baxış", vel_scale=self.vel_scale)
            if not self.seg_free(seg, obstacles, g=0.03):  # baxışa gedən yol da maneəsiz olmalıdır
                continue
            self.run_arm([seg], "yaxın baxış")
            dets, _ = self.observe("arm", center=target, radius=0.15)
            cands2 = [d for d in dets if abs(d.height - det.height) < 0.03]
            if cands2:
                best = min(cands2, key=lambda d: np.linalg.norm(d.center - target))
                self.say(f"  dəqiqləşdirmə: {best.describe()}")
                return best, 1
        self.say("  dəqiqləşdirmə alınmadı — sabit kameranın ölçüsü saxlanır")
        return det, 0

    def verify_held(self, det, T_grasp):
        """YOXLAMA: əşya tutulubmu? — sabit kamera ilə (simulyator həqiqəti DEYİL).

        Qol kamerası tutucuya bərkidildiyi üçün barmaqların görüntüsü heç vaxt dəyişmir; sabit
        kamera isə tutma nöqtəsini bütöv görür: əşya masada qalıbsa, orada öz hündürlüyü ilə
        aşkarlanır (qolun öz klasteri daha hündürdür və bu filtrdən keçmir)."""
        if not self.verify:
            return True
        dets, _ = self.observe("fixed", center=det.center, radius=0.08, n_frames=3)
        for d in dets:
            if abs(d.height - det.height) < 0.02:
                self.say("  yoxlama: əşya hələ masadadır (tutulmadı?)")
                return False
        self.say("  yoxlama: tutma nöqtəsi boşdur — əşya barmaqlardadır")
        return True

    def sweep_search(self, dets):
        """Sabit kamera əşya görmürsə: qol kamerası ilə masa süpürgəsi. Yeni əşyaları qaytarır."""
        new = []
        for x in np.arange(0.50, 0.90, self.sweep_dx):
            for y in np.arange(-0.45, 0.46, self.sweep_dy):
                target = [x, y, 0.0]
                cands = self.look_candidates(target, self.arm_q(), els=(1.05,), n_az=1)
                if not cands:
                    continue
                _, q_look, pos = cands[0]
                self.run_arm([motion.joint_move(self.chain, self.arm_q(), q_look, "süpürgə",
                                                vel_scale=self.vel_scale)], "süpürgə")
                dets2, _ = self.observe("arm", center=target, radius=0.25, n_frames=2)
                for d in dets2:
                    if not self.eligible(d):
                        continue
                    if not any(np.linalg.norm(d.center - k.center) < 0.05 for k in dets + new):
                        new.append(d)
        return new

    def eligible(self, d):
        # uzunluq da məhdudlaşır: divar kimi uzun maneələr (0.14–0.24 m) seçimə düşməsin
        return (d.center[1] < self.place_region_y and d.width <= 0.07 and d.length <= 0.08
                and 0.015 <= d.height <= 0.12)

    def det_index(self, det):
        for i, d in enumerate(self.last_dets):
            if np.linalg.norm(d.center - det.center) < 0.03:
                return i
        return -1

    # ---------------- planlaşdırma ----------------
    def grasp_height(self, H):
        return max(H - 0.025, 0.5 * H, 0.012)

    def approach_variants(self, det):
        """Yanaşma variantları: (ad, T_pre, T_grasp, T_lift). Alət X = yanaşma oxu:
        üst — X aşağı, barmaqlar üfüqi; yan — X üfüqi, barmaqlar üfüqi perpendikulyar;
        əyili — X 30/45° meyilli, barmaqlar üfüqi."""
        c = det.center
        H = det.height
        z_g = self.grasp_height(H)
        z_pre = H + 0.07
        z_carry = z_g + 0.12
        out = []
        if det.shape == "cylinder":
            zys = [wrap(a) for a in np.radians(np.arange(-180, 180, 45))]
            side_azs = zys
        else:
            zys = [wrap(det.yaw + np.pi / 2), wrap(det.yaw - np.pi / 2)]
            side_azs = [det.yaw, det.yaw + np.pi, det.yaw + np.pi / 2, det.yaw - np.pi / 2]
        for zy in zys:  # üstdən
            out.append(("üst", tool_down([c[0], c[1], z_pre], zy),
                        tool_down([c[0], c[1], z_g], zy),
                        tool_down([c[0], c[1], z_carry], zy)))
        for az in side_azs:  # yandan: pre əşyadan 9 sm kənarda, eyni hündürlükdə
            h_az = np.array([np.cos(az), np.sin(az), 0.0])
            finger = np.array([-np.sin(az), np.cos(az), 0.0])
            out.append(("yan", tool_pose(c + 0.09 * h_az, -h_az, finger),
                        tool_pose(c, -h_az, finger),
                        tool_pose([c[0], c[1], z_carry], -h_az, finger)))
        for az in side_azs[:4]:  # əyili
            h_az = np.array([np.cos(az), np.sin(az), 0.0])
            for t in (np.radians(30), np.radians(45)):
                approach = -(np.cos(t) * h_az + np.sin(t) * np.array([0.0, 0.0, 1.0]))
                finger = np.array([-np.sin(az), np.cos(az), 0.0])
                out.append(("əyili", tool_pose(c - 0.09 * approach, approach, finger),
                            tool_pose(c, approach, finger),
                            tool_pose([c[0], c[1], z_carry], approach, finger)))
        return out

    def plan(self, det, slot, exclude=()):
        """Tutma variantlarını xərcə görə sırala, ilk tam toqquşmasız planı qaytar.

        İki lövbər sınanır: cari poza və müşahidə pozası (refine-dən sonra qol maneələrin
        YANINDA qala bilər — müşahidəyə qayıdıb oradan yanaşmaq lazım gələ bilər)."""
        q0 = self.arm_q()
        obstacles = obstacles_from_dets(self.last_dets, skip=self.det_index(det))
        errors = []
        for anchor, via in ((q0, None), (self.q_obs, q0)):
            cands = []
            for name, T_pre, T_grasp, T_lift in self.approach_variants(det):
                if name in exclude:
                    continue
                for q_pre in self.solutions(T_pre, anchor, obstacles):
                    m = self.limit_margin(q_pre)
                    if m < np.radians(1):
                        continue
                    cost = (float(np.max(np.abs(q_pre - anchor)[:5])) + 0.1 * abs(q_pre[5] - anchor[5])
                            + 3.0 * max(0.0, np.radians(15) - m)
                            + (1.0 if via is not None else 0.0))
                    cands.append((cost, name, T_pre, T_grasp, T_lift, q_pre))
            if not cands:
                continue
            cands.sort(key=lambda x: x[0])
            for cost, name, T_pre, T_grasp, T_lift, q_pre in cands[:8]:
                try:
                    return self._plan_with(det, slot, name, T_pre, T_grasp, T_lift, q_pre, anchor,
                                           obstacles, via=via)
                except (PlanError, motion.MotionError) as e:
                    errors.append(str(e))
        raise PlanError("; ".join(errors[-3:]))

    def _plan_with(self, det, slot, vname, T_pre, T_grasp, T_lift, q_pre, q0, obstacles, via=None):
        """Bir yanaşma variantı üçün tam plan: A (eniş) + B (qalxma/keçid/eniş) + C (geri).

        q0 = IK lövbəri; via = faktiki cari poza (q0-dan fərqlidirsə, əvvəlcə q0-a keçid əlavə olunur).
        Keçid namizədləri ardıcıl sınanır (hamısı toqquşma yoxlamasından keçməlidir):
        vint keçid -> oynaq fəzası -> yüksək dolanma -> müşahidə pozası üzərindən."""
        z_g = self.grasp_height(det.height)
        z_carry = z_g + 0.12
        W = det.width
        grip = {"open": min(0.04, W / 2 + 0.015), "close": max(0.0, W / 2 - 0.004),
                "release": min(0.04, W / 2 + 0.012)}
        # qoyma oriyentasiyası: tutmadakı barmaq azimutu saxlanır, alət X aşağı
        zy = float(np.arctan2(T_lift[1, 2], T_lift[0, 2]))
        if det.shape == "cylinder":
            zy_place = zy
        else:
            cands = [wrap(self.slot_yaw + np.pi / 2), wrap(self.slot_yaw - np.pi / 2)]
            zy_place = min(cands, key=lambda a: abs(wrap(a - zy)))
        T = {
            "pre": T_pre, "grasp": T_grasp, "lift": T_lift,
            "above": tool_down([slot[0], slot[1], z_carry], zy_place),
            "place": tool_down([slot[0], slot[1], z_g + 0.002], zy_place),
            "retreat": tool_down([slot[0], slot[1], z_carry], zy_place),
        }
        vs = self.vel_scale
        A = []
        if via is not None:
            A.append(motion.joint_move(self.chain, via, q0, "cari -> müşahidə", vel_scale=vs))
        A += [motion.joint_move(self.chain, q0, q_pre, "müşahidə -> ön-tutma", vel_scale=vs),
              motion.cartesian_move(self.chain, q_pre, T["grasp"], f"eniş ({vname})",
                                    v_lin=self.v_approach, vel_scale=vs)]
        q_g = A[-1].q[-1]
        for s in A:
            if not self.seg_free(s, obstacles, g=grip["open"]):
                raise PlanError(f"{s.name}: maneəyə çox yaxın keçir")

        def screw_transit():
            return [motion.cartesian_move(self.chain, q_lift, T["above"], f"keçid ({self.interp})",
                                          v_lin=self.v_transit, vel_scale=vs, mode=self.interp)]

        def joint_transit():
            q_ab = self.solve(T["above"], q_lift, "qoyma yeri üstü", obstacles)
            return [motion.joint_move(self.chain, q_lift, q_ab, "keçid (oynaq fəzası)", vel_scale=vs)]

        def high_transit():
            # hündürlük maneələrin ən hündüründən yuxarı seçilir: keçid heç bir divara dəyməsin
            h_max = 0.0
            for o in obstacles:
                g = o.geom
                if isinstance(g, Box):
                    h_max = max(h_max, g.T[2, 3] + float(np.max(np.abs(g.T[:3, :3].T @ g.half) @ [0, 0, 1])))
                else:
                    h_max = max(h_max, max(g.a[2], g.b[2]) + g.r)
            z_hi = max(z_carry + 0.15, h_max + 0.12)
            # qalxma: iş zonasının kənarında (bazaya yaxın) düz Kartezian qalxma J3 limitinə dirənir —
            # hündür nöqtəni IK ilə həll et, oynaq fəzasında get; lazım olsa bir az uzaqlaş
            p = np.asarray(det.center[:2], float)
            q_hi_pick = None
            for p2 in (p, p * (min(0.78, np.hypot(*p) + 0.12) / np.hypot(*p))):
                try:
                    q_hi_pick = self.solve(tool_down([p2[0], p2[1], z_hi], zy), q_lift,
                                           "hündür qalxma", obstacles)
                    break
                except PlanError:
                    continue
            if q_hi_pick is None:
                raise PlanError("hündür qalxma: IK həlli yoxdur")
            s1 = motion.joint_move(self.chain, q_lift, q_hi_pick, "hündür qalxma (oynaq fəzası)", vel_scale=vs)
            q_hi = self.solve(tool_down([slot[0], slot[1], z_hi], zy_place), s1.q[-1],
                              "hündür qoyma üstü", obstacles)
            s2 = motion.joint_move(self.chain, s1.q[-1], q_hi, "hündür keçid (oynaq fəzası)", vel_scale=vs)
            return [s1, s2]

        def via_obs_transit():
            s1 = motion.joint_move(self.chain, q_lift, self.q_obs, "keçid: müşahidə via", vel_scale=vs)
            q_ab = self.solve(T["above"], s1.q[-1], "qoyma yeri üstü", obstacles)
            return [s1, motion.joint_move(self.chain, s1.q[-1], q_ab, "keçid: via -> qoyma", vel_scale=vs)]

        B0 = [motion.cartesian_move(self.chain, q_g, T["lift"], "qalxma",
                                    v_lin=self.v_approach * 1.6, vel_scale=vs)]
        q_lift = B0[-1].q[-1]
        B, tname, errs = None, None, []
        for tn, build in (("vint keçid", screw_transit), ("oynaq fəzası", joint_transit),
                          ("yüksək dolanma", high_transit), ("müşahidə via", via_obs_transit)):
            try:
                segs = build()
            except (PlanError, motion.MotionError) as e:
                errs.append(f"{tn}: {e}")
                continue
            Bc = B0 + segs + [motion.cartesian_move(self.chain, segs[-1].q[-1], T["place"],
                                                    "qoyma enişi", v_lin=self.v_approach, vel_scale=vs)]
            if all(self.seg_free(s, obstacles, g=grip["close"], carried=(det, T["grasp"])) for s in Bc):
                B, tname = Bc, tn
                break
            errs.append(f"{tn}: yolda maneə")
        if B is None:
            raise PlanError("keçid toqquşmasız alınmadı — " + "; ".join(errs[-2:]))

        c1 = motion.cartesian_move(self.chain, B[-1].q[-1], T["retreat"], "geri çəkilmə",
                                   v_lin=self.v_approach * 1.6, vel_scale=vs)
        C = [c1, motion.joint_move(self.chain, c1.q[-1], self.q_obs, "-> müşahidə", vel_scale=vs)]
        for s in C:
            if not self.seg_free(s, obstacles, g=grip["release"]):
                raise PlanError(f"{s.name}: maneəyə çox yaxın keçir")
        return {"A": A, "B": B, "C": C, "T": T, "grip": grip, "zy": zy, "zy_place": zy_place,
                "margin": self.limit_margin(q_pre), "variant": vname, "transit": tname}

    # ---------------- icra ----------------
    def _send(self, client, names, t, q, qd):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(names)
        for ti, qi, vi in zip(t[1:], q[1:], qd[1:]):
            p = JointTrajectoryPoint()
            p.positions = [float(x) for x in qi]
            p.velocities = [float(x) for x in vi]
            p.time_from_start = Duration(sec=int(ti), nanosec=int(round((ti % 1.0) * 1e9)) % 1000000000)
            goal.trajectory.points.append(p)
        fut = client.send_goal_async(goal)
        while not fut.done():
            time.sleep(0.01)
        gh = fut.result()
        if gh is None or not gh.accepted:
            raise RuntimeError("trayektoriya qəbul edilmədi")
        res = gh.get_result_async()
        while not res.done():
            time.sleep(0.01)
        r = res.result().result
        if r.error_code != 0:
            raise RuntimeError(f"trayektoriya xətası {r.error_code}: {r.error_string}")

    def run_arm(self, segments, label):
        t, q, qd = motion.concat(segments)
        names = " + ".join(f"{s.name} {s.duration:.1f}s" for s in segments)
        self.say(f"  qol: {names}")
        self._send(self.arm, self.chain.names, t, q, qd)
        time.sleep(0.15)
        T_goal = self.chain.fk(q[-1])
        e_p, e_r = pose_error(self.chain.fk(self.arm_q()), T_goal)
        self.say(f"  {label}: TCP xətası {e_p * 1e3:.2f} mm, {np.degrees(e_r):.2f}° (STATUS mövqelərindən FK)")

    def run_gripper(self, g, label):
        g0 = self.finger()
        T = max(0.4, motion.PEAK * abs(g - g0) / 0.03)
        t = np.linspace(0, T, max(3, int(T / 0.05) + 1))
        s, ds = motion.quintic(t / T), motion.quintic_d(t / T) / T
        q = (g0 + (g - g0) * s)[:, None]
        qd = ((g - g0) * ds)[:, None]
        self._send(self.grip, ["gripper_finger"], t, q, qd)
        time.sleep(0.1)
        self.say(f"  tutucu {label}: {g0 * 2e3:.1f} -> {self.finger() * 2e3:.1f} mm açılış")

    # ---------------- vizual ----------------
    def publish_markers(self, dets, plan=None, slot_idx=None):
        arr = MarkerArray()
        hdr = Header(frame_id="world", stamp=self.get_clock().now().to_msg())
        arr.markers.append(Marker(header=hdr, action=Marker.DELETEALL))
        palette = [(1.0, 0.6, 0.1), (0.2, 0.8, 1.0), (0.9, 0.3, 0.9), (0.6, 1.0, 0.3), (1.0, 1.0, 0.3)]
        for k, d in enumerate(dets):
            col = palette[k % len(palette)]
            m = Marker(header=hdr, ns="aşkarlanan", id=k, action=Marker.ADD)
            m.type = Marker.CYLINDER if d.shape == "cylinder" else Marker.CUBE
            m.pose = pose_msg(make_T(exp_so3([0, 0, d.yaw]), d.center))
            m.scale.x, m.scale.y, m.scale.z = d.length, d.width, d.height
            m.color = ColorRGBA(r=col[0], g=col[1], b=col[2], a=0.35)
            arr.markers.append(m)
            pts = Marker(header=hdr, ns="klaster", id=k, action=Marker.ADD, type=Marker.POINTS)
            pts.scale.x = pts.scale.y = 0.003
            pts.color = ColorRGBA(r=col[0], g=col[1], b=col[2], a=1.0)
            pts.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in d.points[::2]]
            arr.markers.append(pts)
            t = Marker(header=hdr, ns="ölçü", id=k, action=Marker.ADD, type=Marker.TEXT_VIEW_FACING)
            t.pose.position.x, t.pose.position.y = float(d.center[0]), float(d.center[1])
            t.pose.position.z = float(d.height + 0.07)
            t.pose.orientation.w = 1.0
            t.scale.z = 0.018
            t.color = ColorRGBA(r=col[0], g=col[1], b=col[2], a=1.0)
            t.text = f"{d.shape} {d.length * 1e3:.0f}×{d.width * 1e3:.0f}×{d.height * 1e3:.0f} mm"
            arr.markers.append(t)
        for k, s in enumerate(self.slots):
            m = Marker(header=hdr, ns="qoyma yerləri", id=k, action=Marker.ADD, type=Marker.LINE_STRIP)
            R = exp_so3([0, 0, self.slot_yaw])
            corners = [R @ np.array([sx * 0.05, sy * 0.035, 0]) + [s[0], s[1], 0.001]
                       for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1), (-1, -1))]
            m.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in corners]
            m.scale.x = 0.004
            act = slot_idx == k
            m.color = ColorRGBA(r=1.0 if act else 0.2, g=0.9, b=0.2, a=1.0)
            m.pose.orientation.w = 1.0
            arr.markers.append(m)
        if plan is not None:
            m = Marker(header=hdr, ns="TCP yolu", id=0, action=Marker.ADD, type=Marker.LINE_STRIP)
            m.scale.x = 0.003
            m.color = ColorRGBA(r=0.1, g=1.0, b=1.0, a=1.0)
            m.pose.orientation.w = 1.0
            for seg in plan["A"] + plan["B"] + plan["C"]:
                m.points += [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in seg.tcp[::2]]
            arr.markers.append(m)
            for i, key in enumerate(("grasp", "place")):
                T = plan["T"][key]
                a = Marker(header=hdr, ns="barmaq oxu", id=i, action=Marker.ADD, type=Marker.LINE_LIST)
                a.scale.x = 0.004
                a.color = ColorRGBA(r=1.0, g=0.2, b=0.2, a=1.0)
                a.pose.orientation.w = 1.0
                g = plan["grip"]["open"]
                for sgn in (-1, 1):
                    p = T[:3, 3] + sgn * g * T[:3, 2]
                    a.points += [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])),
                                 Point(x=float(p[0]), y=float(p[1]), z=float(p[2] + 0.05))]
                arr.markers.append(a)
        self.pub_markers.publish(arr)

    # ---------------- əsas dövr ----------------
    def free_slot(self, dets):
        for k, s in enumerate(self.slots):
            if all(np.hypot(*(d.center[:2] - s)) > 0.05 for d in dets):
                return k
        return None

    def reset_scene(self):
        if not self.reset_cli.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("/scene/reset xidməti yoxdur")
        fut = self.reset_cli.call_async(Trigger.Request())
        while not fut.done():
            time.sleep(0.02)
        self.say("Səhnə bərpa olundu, yenidən başlayır")

    def pick_one(self, target, slot):
        """Bir əşyanın tam dövrü: yaxın baxış -> plan -> icra -> tutma yoxlaması -> qoyma."""
        det = target.det
        try:
            q0 = self.arm_q()
            obstacles = obstacles_from_dets(self.last_dets, skip=self.det_index(det))
            det_r, n_look = self.refine(det, q0, obstacles)
            plan = self.plan(det_r, slot, exclude=tuple(target.failed))
            target.failed.append(plan["variant"])
            xi = log_so3(plan["T"]["lift"][:3, :3].T @ plan["T"]["above"][:3, :3])
            self.say(f"  plan: yanaşma {plan['variant']}, barmaq oxu {np.degrees(plan['zy']):.1f}° -> "
                     f"{np.degrees(plan['zy_place']):.1f}°, keçid: {plan['transit']}, "
                     f"fırlanma {np.degrees(np.linalg.norm(xi)):.1f}°, "
                     f"limitə ehtiyat {np.degrees(plan['margin']):.0f}°, "
                     f"tutucu {plan['grip']['open'] * 2e3:.0f}/{plan['grip']['close'] * 2e3:.0f} mm")
            self.publish_markers(self.last_dets, plan, None)
            self.run_gripper(plan["grip"]["open"], "aç")
            self.run_arm(plan["A"], "tutma nöqtəsi")
            self.run_gripper(plan["grip"]["close"], "bağla")
            # əvvəlcə qaldır: yoxlama kamerası üçün fon təmiz (masa) olur, klasterlər ayrılır
            self.run_arm(plan["B"][:1], "qaldırma")
            if not self.verify_held(det_r, plan["T"]["grasp"]):
                self.run_gripper(plan["grip"]["open"], "burax (yoxlama keçmədi)")
                return False
            self.run_arm(plan["B"][1:], "qoyma nöqtəsi")
            self.run_gripper(plan["grip"]["release"], "burax")
            self.run_arm(plan["C"], "müşahidə pozası")
            return True
        except (PlanError, motion.MotionError, RuntimeError) as e:
            self.say(f"  alınmadı: {e}")
            return False

    def run(self):
        self.wait_ready()
        self.say("Hazırdır: kameralar, robot modeli, arm_controller, gripper_controller")
        self.run_gripper(0.03, "aç")
        placed = []
        pending = []
        for cycle in range(self.max_cycles):
            self.run_arm([motion.joint_move(self.chain, self.arm_q(), self.q_obs, "-> müşahidə",
                                            vel_scale=self.vel_scale)], "müşahidə pozası")
            dets, _ = self.observe("fixed")
            self.last_dets = dets
            # gözləyənləri yenilə: hələ götürülməmişlər qalır, yerləşdirilənlər düşür
            cur = [d for d in dets if self.eligible(d)]
            pending = [p for p in pending
                       if any(np.linalg.norm(p.det.center - d.center) < 0.05 for d in cur)]
            for d in cur:
                if not any(np.linalg.norm(d.center - p.det.center) < 0.05 for p in pending):
                    pending.append(Pending(d))
            pending.sort(key=lambda p: np.hypot(p.det.center[0], p.det.center[1]))
            k_slot = self.free_slot(dets)
            self.publish_markers(dets, slot_idx=k_slot)
            if not pending and self.search_sweep and self.has_arm_cam:
                self.say("sabit kamera əşya görmür — qol kamerası ilə masa süpürgəsi")
                new = self.sweep_search(dets)
                for d in new:
                    pending.append(Pending(d))
                    dets.append(d)
                self.publish_markers(dets, slot_idx=k_slot)
            if not pending:
                self.say("Götürüləcək əşya qalmadı")
                break
            if k_slot is None:
                self.say("Boş qoyma yeri yoxdur")
                break
            if all(p.attempts >= self.max_grasp_retries for p in pending):
                self.say("Heç bir əşya üçün plan alınmadı — dayanır")
                break
            slot = self.slots[k_slot]
            ok = False
            for target in list(pending):
                if target.attempts >= self.max_grasp_retries:
                    continue
                d = target.det
                self.say(f"Dövr {cycle + 1}: {d.shape} ({d.center[0]:.3f}, {d.center[1]:.3f}) -> "
                         f"yer {k_slot + 1} ({slot[0]:.2f}, {slot[1]:.2f})")
                if self.pick_one(target, slot):
                    placed.append((k_slot, d))
                    pending.remove(target)
                    ok = True
                    break
                target.attempts += 1
                self.say(f"  {target.attempts}/{self.max_grasp_retries} cəhd alınmadı — növbəti əşya sınanır")
            if not ok:
                self.say("Bu dövrdə heç nə götürülmədi")
                break
        self.report(placed)

    def report(self, placed):
        dets, _ = self.observe("fixed")
        self.publish_markers(dets)
        self.say("")
        self.say("NƏTİCƏ (kamera ilə ölçülüb):")
        for k_slot, src in placed:
            s = self.slots[k_slot]
            near = [d for d in dets if np.hypot(*(d.center[:2] - s)) < 0.06]
            if not near:
                self.say(f"  yer {k_slot + 1}: əşya görünmür!")
                continue
            d = min(near, key=lambda d: np.hypot(*(d.center[:2] - s)))
            e = np.hypot(*(d.center[:2] - s)) * 1e3
            ey = "-" if d.shape == "cylinder" else f"{np.degrees(abs(wrap_half(d.yaw - self.slot_yaw))):.1f}°"
            self.say(f"  yer {k_slot + 1}: {d.shape} {d.length * 1e3:.0f}×{d.width * 1e3:.0f}×{d.height * 1e3:.0f} mm, "
                     f"mərkəz xətası {e:.1f} mm, yaw xətası {ey}")
        time.sleep(0.3)
        if self.truth:
            self.say("YOXLAMA (simulyatorun həqiqi pozaları, planlaşdırıcı bunları görmür):")
            for o in self.truth["objects"]:
                p = np.array([o["x"], o["y"]])
                k = int(np.argmin([np.hypot(*(p - s)) for s in self.slots]))
                e = np.hypot(*(p - self.slots[k])) * 1e3
                ey = "-" if o["shape"] == "cylinder" else f"{np.degrees(abs(wrap_half(o['yaw'] - self.slot_yaw))):.1f}°"
                where = f"yer {k + 1}: xəta {e:.1f} mm, yaw {ey}" if e < 60 else "qoyma yerində deyil"
                self.say(f"  {o['name']:10s} ({o['x']:.3f}, {o['y']:.3f}, z {o['z'] * 1e3:.0f} mm) {where}")
            self.say(f"  barmaq toqquşmaları: {self.truth['collisions']}, "
                     f"qol toqquşmaları: {self.truth.get('arm_collisions', 0)}")


def main():
    rclpy.init()
    node = PickPlace()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    code = 0
    try:
        if node.auto_start:
            time.sleep(node.start_delay)
            node.run()
            while node.loop and rclpy.ok():
                time.sleep(3.0)
                node.reset_scene()
                time.sleep(1.0)
                node.run()
    except KeyboardInterrupt:
        pass
    except Exception as e:  # noqa: BLE001
        node.get_logger().error(f"Dayandı: {e}")
        code = 1
    node.destroy_node()
    rclpy.try_shutdown()
    raise SystemExit(code)


if __name__ == "__main__":
    main()
