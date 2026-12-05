"""Dərinlik kamerası ilə əşyanı götür və başqa yerə qoy.

Dövr (hər əşya üçün):
  1. müşahidə pozası -> N kadrın pikselbəpiksel medianı -> perception.detect_objects
  2. hədəf: qoyma yerlərindən (slot) boşu; tutma: alət X aşağı, barmaqlar əşyanın qısa oxu boyunca
  3. plan (hamısı icradan ƏVVƏL yoxlanır — IK, oynaq limitləri, masa ilə məsafə):
       oynaq keçidi -> ön-tutma (yuxarıda)   | Kartezian eniş (düz xətt)
       tut                                   |
       Kartezian qalxma -> SE(3) vint keçidi -> Kartezian eniş
       burax                                 |
       Kartezian qalxma -> oynaq keçidi müşahidə pozasına
  4. icra: arm_controller və gripper_controller (FollowJointTrajectory) -> CAN -> node-lar
Sonda: yenidən müşahidə, hər əşyanın yerləşməsi kamera ilə ölçülür (və simulyatorun həqiqəti ilə).

Kinematika tamamilə Lie qrupları üzərindədir (kinematics.py): PoE FK, gövdə Yakobianı,
log(T⁻¹T_hədəf) ilə Nyuton IK; keçidlər SE(3) geodezikləri T₀·exp(s·log(T₀⁻¹T₁)).
"""
import os

# numpy-nin çox axınlı BLAS-ı boş yerə bütün nüvələri tutur və controller_manager-in 500 Hz dövrünü
# gecikdirir (CAN stream watchdog-u). Bu node-lara bir axın kifayətdir. numpy-dən ƏVVƏL olmalıdır.
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")

import json  # noqa: E402
import threading
import time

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

from . import motion
from .kinematics import PoeChain, UrdfModel, missing_links
from .lie import exp_so3, log_so3, make_T, pose_error
from .perception import PerceptionConfig, detect_objects
from .raycast import CameraIntrinsics
from .world_sim import OPT_FRAME, pose_msg

DEG = np.pi / 180.0


def tool_down(p, z_yaw):
    """Alət X aşağı, alət Z (barmaq oxu) üfüqi, azimutu z_yaw."""
    zt = np.array([np.cos(z_yaw), np.sin(z_yaw), 0.0])
    xt = np.array([0.0, 0.0, -1.0])
    return make_T(np.column_stack([xt, np.cross(zt, xt), zt]), np.asarray(p, float))


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def wrap_half(a):
    return (a + np.pi / 2) % np.pi - np.pi / 2


class PlanError(RuntimeError):
    pass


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

        self.lock = threading.Lock()
        self.model = self.chain = None
        self.q = {}
        self.frames = []  # (qəbul vaxtı, dərinlik m)
        self.intr = None
        self.truth = None
        self.log_lines = []

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/robot_description", self.on_description, latched)
        self.create_subscription(JointState, "/joint_states", self.on_joints, 20)
        self.create_subscription(Image, "/camera/depth/image_raw", self.on_depth, 3)
        self.create_subscription(CameraInfo, "/camera/depth/camera_info", self.on_info, 3)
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
        self.get_logger().info("Vint oxları (q = 0, dünya çərçivəsi, Sᵢ = (ω, v)):")
        for name, S in zip(self.chain.names, self.chain.S):
            self.get_logger().info(f"  {name}: ω = {np.round(S[:3], 3)}  v = {np.round(S[3:], 3)}")

    def on_joints(self, msg):
        with self.lock:
            self.q.update(zip(msg.name, msg.position))

    def on_depth(self, msg):
        if msg.encoding != "16UC1":
            return
        d = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width).astype(np.float64) / 1000.0
        with self.lock:
            self.frames.append((time.monotonic(), d))
            self.frames = self.frames[-12:]

    def on_info(self, msg):
        if self.intr is None:
            fx = msg.k[0]
            hfov = 2 * np.degrees(np.arctan(msg.width / 2.0 / fx))
            self.intr = CameraIntrinsics(msg.width, msg.height, hfov)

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

    def wait_ready(self, timeout=60.0):
        t0 = time.monotonic()
        while rclpy.ok() and time.monotonic() - t0 < timeout:
            with self.lock:
                ok = self.chain is not None and "joint_6" in self.q and "gripper_finger" in self.q
            if ok and self.intr is not None and self.frames:
                break
            time.sleep(0.1)
        else:
            raise RuntimeError("robot_description / joint_states / kamera gəlmədi")
        for c, n in ((self.arm, "arm_controller"), (self.grip, "gripper_controller")):
            if not c.wait_for_server(timeout_sec=30.0):
                raise RuntimeError(f"{n} tapılmadı")

    def clearance_ok(self, q, g=0.03, z_min_link=0.05, z_min_tip=0.003):
        poses = self.model.link_poses({**dict(zip(self.chain.names, q)), "gripper_finger": g})
        if any(poses[ln][2, 3] < z_min_link for ln in ("link_3", "link_4", "link_5")):
            return False
        return poses["tool0"][2, 3] - 0.005 > z_min_tip

    def seeds_for(self, p, q_ref):
        """IK başlanğıcları: cari vəziyyət + üç həll ailəsi (dirsək yuxarı; bilək çevrilmiş — bazaya yaxın
        nöqtələr üçün, J4 ≈ +95°, J5 = 180°; uzanmış qol — uzaq nöqtələr), hər biri üç J6 bucağı ilə."""
        az = np.arctan2(p[1], p[0])
        s = [q_ref, self.q_obs]
        for base in (np.radians([0, -55, -34, -89, 0, 0]), np.radians([0, -55, -30, 95, 180, 0]),
                     np.radians([0, -20, 0, -70, 0, 0])):
            for j6 in (0.0, np.pi / 2, -np.pi / 2):
                b = base.copy(); b[0] = az; b[5] = j6
                s.append(b)
        return s

    def solve(self, T, q_ref, label):
        sols = self.solutions(T, q_ref)
        if not sols:
            raise PlanError(f"{label}: IK həlli yoxdur (və ya masaya çox yaxındır)")
        return sols[0]

    def solutions(self, T, q_ref):
        """Bütün başlanğıclardan fərqli IK həlləri (masa ilə məsafəsi yaxşı olanlar), q_ref-ə yaxınlığa görə."""
        out = []
        for s0 in self.seeds_for(T[:3, 3], q_ref):
            q, ok, _ = self.chain.ik(T, s0)
            if ok and self.clearance_ok(q) and all(np.max(np.abs(q - o)) > 1e-3 for o in out):
                out.append(q)
        out.sort(key=lambda q: float(np.max(np.abs(q - q_ref))))
        return out

    def limit_margin(self, q):
        """J1–J4 üçün ən yaxın oynaq limitinə qədər məsafə (rad)."""
        lo, hi = self.chain.lower[:4], self.chain.upper[:4]
        return float(np.min(np.minimum(q[:4] - lo, hi - q[:4])))

    # ---------------- qavrayış ----------------
    def observe(self):
        t_req = time.monotonic() + 0.3  # dayandıqdan sonra kadrlar
        while rclpy.ok():
            with self.lock:
                fresh = [d for t, d in self.frames if t > t_req]
            if len(fresh) >= self.n_frames:
                break
            time.sleep(0.05)
        stack = np.stack(fresh[-self.n_frames:])
        stack[stack == 0] = np.nan
        with np.errstate(all="ignore"):
            med = np.nanmedian(stack, axis=0)
        depth = np.nan_to_num(med, nan=0.0)
        t0 = time.monotonic()
        dets, info = detect_objects(depth, self.intr, self.T_opt, PerceptionConfig())
        n = info.get("plane_n")
        if n is not None:
            tilt = np.degrees(np.arccos(min(1.0, abs(n[2]))))
            self.say(f"Kamera: {self.n_frames} kadr medianı; masa müstəvisi (RANSAC) meyl {tilt:.2f}°, "
                     f"hündürlük {-info['plane_d'] * 1e3:+.1f} mm, rms {info['plane_rms'] * 1e3:.1f} mm; "
                     f"{len(dets)} əşya, {1e3 * (time.monotonic() - t0):.0f} ms")
        for k, d in enumerate(dets):
            self.say(f"  [{k}] {d.describe()}")
        return dets

    # ---------------- planlaşdırma ----------------
    def grasp_height(self, H):
        return max(H - 0.025, 0.5 * H, 0.012)

    def plan(self, det, slot):
        """Tutma variantlarını (barmaq istiqaməti × IK həll ailəsi) xərcə görə sırala, ilk tam mümkün planı qaytar.
        Əvvəl keçid SE(3) geodezikası ilə sınanır; heç bir variantda alınmasa, oynaq fəzası ilə."""
        q0 = self.arm_q()
        z_pre = det.height + 0.06
        c = det.center
        if det.shape == "cylinder":
            yaws = [wrap(a) for a in np.radians(np.arange(-180, 180, 45))]
        else:
            yaws = [wrap(det.yaw + np.pi / 2), wrap(det.yaw - np.pi / 2)]
        cands = []
        for zy in yaws:
            for q_pre in self.solutions(tool_down([c[0], c[1], z_pre], zy), q0):
                m = self.limit_margin(q_pre)
                if m < np.radians(3):
                    continue
                cost = (float(np.max(np.abs(q_pre - q0)[:5])) + 0.1 * abs(q_pre[5] - q0[5])
                        + 3.0 * max(0.0, np.radians(15) - m))
                cands.append((cost, zy, q_pre))
        if not cands:
            raise PlanError("heç bir tutma oriyentasiyası üçün IK yoxdur")
        cands.sort(key=lambda x: x[0])
        errors = []
        for allow_joint in (False, True):
            for cost, zy, q_pre in cands[:6]:
                try:
                    return self._plan_with(det, slot, zy, q_pre, q0, allow_joint)
                except (PlanError, motion.MotionError) as e:
                    errors.append(str(e))
        raise PlanError("; ".join(errors[-3:]))

    def _plan_with(self, det, slot, zy, q_pre, q0, allow_joint):
        z_g = self.grasp_height(det.height)
        z_pre = det.height + 0.06
        z_carry = z_g + 0.12
        c = det.center
        # qoyma: əşyanın uzun oxu slot_yaw olmalıdır -> alət Z ona perpendikulyar; ən kiçik fırlanma
        if det.shape == "cylinder":
            zy_place = zy
        else:
            cands = [wrap(self.slot_yaw + np.pi / 2), wrap(self.slot_yaw - np.pi / 2)]
            zy_place = min(cands, key=lambda a: abs(wrap(a - zy)))
        T = {
            "pre": tool_down([c[0], c[1], z_pre], zy),
            "grasp": tool_down([c[0], c[1], z_g], zy),
            "lift": tool_down([c[0], c[1], z_carry], zy),
            "above": tool_down([slot[0], slot[1], z_carry], zy_place),
            "place": tool_down([slot[0], slot[1], z_g + 0.002], zy_place),
            "retreat": tool_down([slot[0], slot[1], z_carry], zy_place),
        }
        vs = self.vel_scale
        A = [motion.joint_move(self.chain, q0, q_pre, "müşahidə -> ön-tutma", vel_scale=vs),
             motion.cartesian_move(self.chain, q_pre, T["grasp"], "eniş", v_lin=self.v_approach, vel_scale=vs)]
        q_g = A[-1].q[-1]
        B = [motion.cartesian_move(self.chain, q_g, T["lift"], "qalxma", v_lin=self.v_approach * 1.6, vel_scale=vs)]
        if not allow_joint:
            B.append(motion.cartesian_move(self.chain, B[-1].q[-1], T["above"], f"keçid ({self.interp})",
                                           v_lin=self.v_transit, vel_scale=vs, mode=self.interp))
        else:
            q_ab = self.solve(T["above"], B[-1].q[-1], "qoyma yeri üstü")
            B.append(motion.joint_move(self.chain, B[-1].q[-1], q_ab, "keçid (oynaq fəzası)", vel_scale=vs))
        B.append(motion.cartesian_move(self.chain, B[-1].q[-1], T["place"], "qoyma enişi", v_lin=self.v_approach,
                                       vel_scale=vs))
        C = [motion.cartesian_move(self.chain, B[-1].q[-1], T["retreat"], "geri çəkilmə",
                                   v_lin=self.v_approach * 1.6, vel_scale=vs)]
        C.append(motion.joint_move(self.chain, C[-1].q[-1], self.q_obs, "-> müşahidə", vel_scale=vs))
        # bütün yol boyu masa ilə məsafə
        for seg in A + B + C:
            for q in seg.q[::5]:
                if not self.clearance_ok(q):
                    raise PlanError(f"{seg.name}: masaya toxunma riski")
        W = det.width
        grip = {"open": min(0.04, W / 2 + 0.015), "close": max(0.0, W / 2 - 0.004),
                "release": min(0.04, W / 2 + 0.012)}
        return {"A": A, "B": B, "C": C, "T": T, "grip": grip, "zy": zy, "zy_place": zy_place,
                "margin": self.limit_margin(q_pre)}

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

    def run(self):
        self.wait_ready()
        self.say("Hazırdır: kamera, robot modeli, arm_controller, gripper_controller")
        self.run_gripper(0.03, "aç")
        placed = []
        for cycle in range(self.max_cycles):
            self.run_arm([motion.joint_move(self.chain, self.arm_q(), self.q_obs, "-> müşahidə",
                                            vel_scale=self.vel_scale)], "müşahidə pozası")
            dets = self.observe()
            todo = [d for d in dets if d.center[1] < self.place_region_y and d.width <= 0.07 and d.height >= 0.015]
            k_slot = self.free_slot(dets)
            self.publish_markers(dets, slot_idx=k_slot)
            if not todo:
                self.say("Götürüləcək əşya qalmadı")
                break
            if k_slot is None:
                self.say("Boş qoyma yeri yoxdur")
                break
            det = min(todo, key=lambda d: np.hypot(d.center[0], d.center[1]))
            slot = self.slots[k_slot]
            self.say(f"Dövr {cycle + 1}: {det.shape} ({det.center[0]:.3f}, {det.center[1]:.3f}) -> "
                     f"yer {k_slot + 1} ({slot[0]:.2f}, {slot[1]:.2f})")
            try:
                plan = self.plan(det, slot)
            except (PlanError, motion.MotionError) as e:
                self.say(f"  plan alınmadı: {e}")
                break
            xi = log_so3(plan["T"]["lift"][:3, :3].T @ plan["T"]["above"][:3, :3])
            self.say(f"  plan: barmaq oxu {np.degrees(plan['zy']):.1f}° -> {np.degrees(plan['zy_place']):.1f}°, "
                     f"limitə qədər ehtiyat {np.degrees(plan['margin']):.0f}°, "
                     f"keçiddə fırlanma {np.degrees(np.linalg.norm(xi)):.1f}°, "
                     f"tutucu {plan['grip']['open'] * 2e3:.0f}/{plan['grip']['close'] * 2e3:.0f} mm")
            self.publish_markers(dets, plan, k_slot)
            self.run_gripper(plan["grip"]["open"], "aç")
            self.run_arm(plan["A"], "tutma nöqtəsi")
            self.run_gripper(plan["grip"]["close"], "bağla")
            self.run_arm(plan["B"], "qoyma nöqtəsi")
            self.run_gripper(plan["grip"]["release"], "burax")
            self.run_arm(plan["C"], "müşahidə pozası")
            placed.append((k_slot, det))
        self.report(placed)

    def report(self, placed):
        dets = self.observe()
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
            self.say(f"  barmaq toqquşmaları: {self.truth['collisions']}")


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
