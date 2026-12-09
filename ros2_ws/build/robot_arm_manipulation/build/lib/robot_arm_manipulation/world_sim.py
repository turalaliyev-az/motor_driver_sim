"""Səhnə simulyatoru: masadakı əşyalar + dərinlik kamerası + tutucu ilə təmas.

Robotun hərəkəti burada simulyasiya OLUNMUR: oynaq vəziyyəti /joint_states-dən gəlir, yəni
CAN node-larının (node_emu və ya real sürücülər) bildirdiyi faktiki mövqedir. Bu node yalnız
"dünyanı" əlavə edir: kamera robotu da görür (URDF vizualları şüa izləmə ilə).

Nəşr edir:
  /camera/depth/image_raw    sensor_msgs/Image 16UC1 (mm), çərçivə camera_depth_optical_frame
  /camera/depth/camera_info  sensor_msgs/CameraInfo
  /camera/depth/points       sensor_msgs/PointCloud2 (RViz üçün, hər 2-ci piksel)
  /scene/markers             visualization_msgs/MarkerArray — əşyalar (həqiqi pozalar)
  /scene/objects_truth       std_msgs/String (JSON) — YALNIZ yoxlama üçün, planlaşdırıcı istifadə etmir
Xidmət:
  /scene/reset               std_srvs/Trigger — əşyaları başlanğıc yerinə qaytar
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
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2, PointField
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from .collision import Box, Capsule, aabb_overlap, arm_geoms, geom_aabb, geom_dist
from .kinematics import UrdfModel, missing_links
from .lie import rot_to_quat
from .raycast import CameraIntrinsics, DepthRenderer, backproject
from .scene import Scene, make_object

OPT_FRAME = "camera_depth_optical_frame"          # sabit kamera (eye-to-hand)
OPT_FRAME_ARM = "camera_arm_depth_optical_frame"  # qol üzərində kamera (eye-in-hand)


def scene_object_geom(o):
    """SceneObject -> toqquşma həndəsəsi (qutu / şaquli silindr)."""
    if o.shape == "cylinder":
        h = o.size[2]
        p = o.T[:3, 3]
        return Capsule(p - [0, 0, h / 2], p + [0, 0, h / 2], o.size[0] / 2)
    return Box(o.T, 0.5 * o.size)


def pose_msg(T):
    p = Pose()
    p.position.x, p.position.y, p.position.z = (float(v) for v in T[:3, 3])
    w, x, y, z = rot_to_quat(T[:3, :3])
    p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z = float(w), float(x), float(y), float(z)
    return p


def load_scene(path):
    cfg = yaml.safe_load(open(path))
    return [make_object(o["name"], o["shape"], o["size"], o["x"], o["y"], np.radians(o.get("yaw_deg", 0.0)),
                        o.get("color", [0.7, 0.7, 0.7])) for o in cfg["objects"]]


class WorldSim(Node):
    def __init__(self):
        super().__init__("world_sim")
        share = get_package_share_directory("robot_arm_manipulation")
        self.declare_parameter("scene_file", os.path.join(share, "config", "scene.yaml"))
        self.declare_parameter("camera_rate", 4.0)
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("hfov_deg", 69.4)
        self.declare_parameter("noise", True)
        self.declare_parameter("camera_arm", True)          # qol üzərində kamera
        self.declare_parameter("camera_arm_rate", 3.0)      # Hz (aşağı ayırdetmə, CPU üçün)
        self.declare_parameter("camera_arm_width", 320)
        self.declare_parameter("camera_arm_height", 240)
        self.declare_parameter("camera_arm_hfov_deg", 69.4)
        gp = self.get_parameter
        self.scene_file = gp("scene_file").value
        self.intr = CameraIntrinsics(gp("width").value, gp("height").value, gp("hfov_deg").value)
        self.noise = bool(gp("noise").value)
        self.renderer = DepthRenderer(self.intr, seed=42)
        self.camera_arm = bool(gp("camera_arm").value)
        self.intr_arm = CameraIntrinsics(gp("camera_arm_width").value, gp("camera_arm_height").value,
                                         gp("camera_arm_hfov_deg").value)
        self.renderer_arm = DepthRenderer(self.intr_arm, seed=43)
        self.arm_cam_rate = float(gp("camera_arm_rate").value)

        self.lock = threading.Lock()
        self.scene = Scene(load_scene(self.scene_file))
        self.n_events = 0
        self.arm_coll = set()        # hazırda qolla təmasda olan əşyalar (hadisə təkrarlanmasın)
        self.n_arm_collisions = 0    # qol–əşya toqquşmalarının ümumi sayı (həqiqət)
        self.n_frames, self.render_s, self.t_stat = 0, 0.0, None
        self.model = None
        self.visuals = None
        self.q = None
        self.q_stamp = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/robot_description", self.on_description, latched)
        self.create_subscription(JointState, "/joint_states", self.on_joints, 20)
        self.pub_depth = self.create_publisher(Image, "/camera/depth/image_raw", 5)
        self.pub_info = self.create_publisher(CameraInfo, "/camera/depth/camera_info", 5)
        self.pub_cloud = self.create_publisher(PointCloud2, "/camera/depth/points", 2)
        self.pub_depth_arm = self.create_publisher(Image, "/camera_arm/depth/image_raw", 5)
        self.pub_info_arm = self.create_publisher(CameraInfo, "/camera_arm/depth/camera_info", 5)
        self.pub_markers = self.create_publisher(MarkerArray, "/scene/markers", 5)
        self.pub_truth = self.create_publisher(String, "/scene/objects_truth", 5)
        self.create_service(Trigger, "/scene/reset", self.on_reset)

        render_group = MutuallyExclusiveCallbackGroup()
        self.create_timer(0.02, self.physics_step)  # 50 Hz (tutucu ≤ 40 mm/s: addımda ≤ 0.8 mm)
        self.create_timer(0.1, self.publish_scene)
        self.create_timer(1.0 / gp("camera_rate").value, self.render_step, callback_group=render_group)
        if self.camera_arm:
            self.create_timer(1.0 / self.arm_cam_rate, self.render_arm_step, callback_group=render_group)
        self.get_logger().info(f"Səhnə: {len(self.scene.objects)} əşya ({self.scene_file}); kamera "
                               f"{self.intr.width}×{self.intr.height}, HFOV {self.intr.hfov_deg}°")

    # ---- giriş ----
    def on_description(self, msg):
        model = UrdfModel(msg.data)
        miss = missing_links(model)
        if miss:
            self.get_logger().warn(f"/robot_description başqa robotundur (yoxdur: {', '.join(miss)}) — nəzərə alınmır. "
                                   f"Eyni ROS_DOMAIN_ID-də başqa sistem işləyir?")
            return
        with self.lock:
            self.model = model
            self.visuals = model.visuals()
        self.get_logger().info(f"URDF: {len(self.visuals)} vizual primitiv şüa izləməyə daxil edildi")

    def on_joints(self, msg):
        with self.lock:
            q = dict(self.q or {})
            q.update(zip(msg.name, msg.position))
            self.q = q
            self.q_stamp = msg.header.stamp

    def on_reset(self, req, res):
        with self.lock:
            self.scene = Scene(load_scene(self.scene_file))
            self.n_events = 0
        res.success = True
        res.message = "səhnə bərpa olundu"
        self.get_logger().info("Səhnə başlanğıc vəziyyətinə qaytarıldı")
        return res

    # ---- fizika ----
    def physics_step(self):
        with self.lock:
            if self.model is None or self.q is None:
                return
            poses = self.model.link_poses(self.q)
            t = self.get_clock().now().nanoseconds * 1e-9
            self.scene.step(t, poses["tool0"], float(self.q.get("gripper_finger", 0.0)))
            # qol–əşya toqquşması (barmaqlardan başqa bütün qol): həqiqət ölçüsü, planlaşdırıcıya görünmür.
            # AABB ön-süzgəci: 50 Hz-də 30×N dəqiq məsafə hesabı render-i kiliddə saxlayırdı.
            arm = [(name, g, geom_aabb(g)) for name, g in arm_geoms(self.model, poses)]
            for o in self.scene.objects:
                if o.attached:
                    continue
                og = scene_object_geom(o)
                ob = geom_aabb(og)
                d = np.inf
                for name, g, ab in arm:
                    if aabb_overlap(ab, ob):
                        d = min(d, geom_dist(g, og))
                if d < -0.002 and o.name not in self.arm_coll:
                    self.arm_coll.add(o.name)
                    self.n_arm_collisions += 1
                    self.scene.events.append(
                        (t, f"TOQQUŞMA: qol {o.name} ilə (girinti {-d * 1e3:.0f} mm)"))
                elif d >= -0.002:
                    self.arm_coll.discard(o.name)
            new = self.scene.events[self.n_events:]
            self.n_events = len(self.scene.events)
        for _, text in new:
            # rclpy xətası: eyni logger-də warn() ilə info() qarışdırmaq olmur
            # ("Logger severity cannot be changed between calls") — hamısı info ilə gedir.
            self.get_logger().info(text)

    # ---- kamera ----
    def _render_camera(self, intr, renderer, T_opt, pub_depth, pub_info, name, frame_id):
        with self.lock:
            if self.model is None or self.q is None:
                return
            poses = self.model.link_poses(self.q)
            prims = [(poses[link] @ T, shape) for link, T, shape in self.visuals]
            prims += [(o.T.copy(), o.primitive()) for o in self.scene.objects]
            stamp = self.q_stamp
        t0 = time.monotonic()
        depth, _ = renderer.render(T_opt, prims, noise=self.noise)
        self.render_s += time.monotonic() - t0
        self.n_frames += 1
        if self.t_stat is None:
            self.t_stat = t0
        elif t0 - self.t_stat > 30.0:
            self.get_logger().info(f"{name} kamera: {self.n_frames / (t0 - self.t_stat):.1f} kadr/s, "
                                   f"şüa izləmə {1e3 * self.render_s / self.n_frames:.0f} ms/kadr")
            self.n_frames, self.render_s, self.t_stat = 0, 0.0, t0
        hdr = Header(stamp=stamp, frame_id=frame_id)

        img = Image(header=hdr, height=intr.height, width=intr.width, encoding="16UC1",
                    is_bigendian=0, step=intr.width * 2)
        img.data = np.round(depth * 1000.0).astype(np.uint16).tobytes()
        pub_depth.publish(img)

        info = CameraInfo(header=hdr, height=intr.height, width=intr.width,
                          distortion_model="plumb_bob")
        info.d = [0.0] * 5
        info.k = [float(v) for v in intr.K().ravel()]
        info.r = [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0]
        info.p = [intr.fx, 0.0, intr.cx, 0.0, 0.0, intr.fy, intr.cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        pub_info.publish(info)

    def render_step(self):
        with self.lock:
            if self.model is None or self.q is None:
                return
            T_opt = self.model.link_poses(self.q)[OPT_FRAME]
        self._render_camera(self.intr, self.renderer, T_opt, self.pub_depth, self.pub_info,
                            "sabit", OPT_FRAME)

    def render_arm_step(self):
        if not self.camera_arm:
            return
        with self.lock:
            if self.model is None or self.q is None:
                return
            T_opt = self.model.link_poses(self.q)[OPT_FRAME_ARM]
        self._render_camera(self.intr_arm, self.renderer_arm, T_opt, self.pub_depth_arm,
                            self.pub_info_arm, "qol", OPT_FRAME_ARM)

        if self.pub_cloud.get_subscription_count() > 0:
            P = backproject(depth, self.intr, stride=2).astype(np.float32)
            cloud = PointCloud2(header=hdr, height=1, width=len(P), is_bigendian=False, point_step=12,
                                row_step=12 * len(P), is_dense=True)
            cloud.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                            for i, n in enumerate("xyz")]
            cloud.data = P.tobytes()
            self.pub_cloud.publish(cloud)

    # ---- vizual və həqiqət ----
    def publish_scene(self):
        with self.lock:
            objs = [(o.name, o.shape, o.size.copy(), o.T.copy(), o.color, o.attached) for o in self.scene.objects]
            n_coll = self.scene.n_collisions
            n_arm_coll = self.n_arm_collisions
        arr = MarkerArray()
        now = self.get_clock().now().to_msg()
        truth = {"collisions": n_coll, "arm_collisions": n_arm_coll, "objects": []}
        for i, (name, shape, size, T, color, attached) in enumerate(objs):
            m = Marker(header=Header(stamp=now, frame_id="world"), ns="objects", id=i, action=Marker.ADD)
            m.type = Marker.CUBE if shape == "box" else Marker.CYLINDER
            m.pose = pose_msg(T)
            m.scale.x, m.scale.y, m.scale.z = (float(v) for v in size)
            m.color.r, m.color.g, m.color.b = (float(c) for c in color)
            m.color.a = 1.0
            arr.markers.append(m)
            t = Marker(header=m.header, ns="labels", id=i, action=Marker.ADD, type=Marker.TEXT_VIEW_FACING)
            t.pose.position.x, t.pose.position.y = float(T[0, 3]), float(T[1, 3])
            t.pose.position.z = float(T[2, 3] + size[2] / 2 + 0.03)
            t.pose.orientation.w = 1.0
            t.scale.z = 0.022
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            t.text = name + (" (tutulub)" if attached else "")
            arr.markers.append(t)
            yaw = float(np.arctan2(T[1, 0], T[0, 0]))
            truth["objects"].append({"name": name, "shape": shape, "size": [float(v) for v in size],
                                     "x": float(T[0, 3]), "y": float(T[1, 3]), "z": float(T[2, 3]),
                                     "yaw": yaw, "attached": attached})
        self.pub_markers.publish(arr)
        self.pub_truth.publish(String(data=json.dumps(truth)))


def main():
    rclpy.init()
    node = WorldSim()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
