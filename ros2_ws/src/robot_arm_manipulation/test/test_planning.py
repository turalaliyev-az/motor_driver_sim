"""Çətin yerlərdə planlaşdırma və toqquşma modelinin yoxlanışı (pytest).

URDF xacro ilə yaradılır (robot_arm_description quraşdırılmış olmalıdır: source install/setup.bash).
PickPlace node-u rclpy ilə qurulur, amma spin olunmur: planlaşdırma və toqquşma ROS-dan asılı deyil.
"""
import shutil
import subprocess

import numpy as np
import pytest

import rclpy

from robot_arm_manipulation import collision as col
from robot_arm_manipulation.kinematics import PoeChain, UrdfModel
from robot_arm_manipulation.lie import inv_se3, make_T
from robot_arm_manipulation.perception import Detection
from robot_arm_manipulation.pick_place import PickPlace
from robot_arm_manipulation.raycast import CameraIntrinsics, DepthRenderer
from robot_arm_manipulation.scene import Scene
from robot_arm_manipulation.world_sim import OPT_FRAME, OPT_FRAME_ARM, load_scene

RNG = np.random.default_rng(11)

# çətin səhnənin aşkarlamaları (sabit kamera nə görür): divarlar + silindr + adi qutu.
# qutu_cetin sabit kameradan GİZLİDİR — onu ayrıca əlavə edirik (süpürgə tapır).
HARD_DETS = [
    Detection(np.array([0.87, -0.33, 0.14]), np.pi / 2, 0.24, 0.04, 0.28, "box", 100, 0.9),
    Detection(np.array([0.75, -0.23, 0.07]), 0.0, 0.20, 0.04, 0.14, "box", 100, 0.9),
    Detection(np.array([0.75, -0.43, 0.07]), 0.0, 0.20, 0.04, 0.14, "box", 100, 0.9),
    Detection(np.array([0.55, -0.05, 0.03]), 0.0, 0.05, 0.05, 0.06, "cylinder", 100, 0.8),
    Detection(np.array([0.60, 0.20, 0.025]), 0.44, 0.06, 0.035, 0.05, "box", 100, 0.9),
]
QUTU_CETIN = Detection(np.array([0.75, -0.33, 0.015]), 0.0, 0.06, 0.04, 0.03, "box", 100, 0.9)


@pytest.fixture(scope="module")
def model():
    if shutil.which("xacro") is None:
        pytest.skip("xacro yoxdur")
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory("robot_arm_description")
    except Exception:
        pytest.skip("robot_arm_description tapılmadı (source install/setup.bash)")
    xml = subprocess.run(["xacro", f"{share}/urdf/robot_arm.urdf.xacro"], check=True, capture_output=True,
                         text=True).stdout
    return UrdfModel(xml)


@pytest.fixture(scope="module")
def chain(model):
    return PoeChain(model, "base_link", "tool0")


@pytest.fixture(scope="module")
def pp(model, chain):
    if not rclpy.ok():
        rclpy.init()
    node = PickPlace()
    node.model = model
    node.chain = chain
    node.T_opt = model.link_poses({})[OPT_FRAME]
    p0 = model.link_poses({})
    node.T_tool_cam = inv_se3(p0["tool0"]) @ p0[OPT_FRAME_ARM]
    node.has_arm_cam = True
    # başlanğıc poza = müşahidə pozası (real dövrdə run() əvvəlcə oraya gedir)
    node.q = dict(zip(node.chain.names, node.q_obs), gripper_finger=0.03)
    yield node
    node.destroy_node()


# ---------- toqquşma həndəsəsi ----------

def test_seg_seg_bruteforce():
    for _ in range(30):
        a0, a1 = RNG.uniform(-1, 1, 3), RNG.uniform(-1, 1, 3)
        b0, b1 = RNG.uniform(-1, 1, 3), RNG.uniform(-1, 1, 3)
        sa = np.linspace(0, 1, 400)
        sb = np.linspace(0, 1, 400)
        pa = a0 + sa[:, None] * (a1 - a0)
        pb = b0 + sb[:, None] * (b1 - b0)
        brute = np.min(np.linalg.norm(pa[:, None, :] - pb[None, :, :], axis=2))
        assert col.seg_seg_dist(a0, a1, b0, b1) == pytest.approx(brute, abs=3e-3)


def test_capsule_box_bruteforce():
    for _ in range(20):
        cap = col.Capsule(RNG.uniform(-0.5, 0.5, 3), RNG.uniform(-0.5, 0.5, 3), 0.1)
        box = col.Box(make_T(np.eye(3), RNG.uniform(-0.5, 0.5, 3)), RNG.uniform(0.05, 0.2, 3))
        s = np.linspace(0, 1, 2000)
        pts = cap.a + s[:, None] * (cap.b - cap.a)
        brute = min(col._point_box_clearance(p, box) for p in pts) - cap.r
        d = col.capsule_box_dist(cap, box)
        if brute > 0:  # ayrıdırlar: dəqiq məsafə müqayisə olunur
            assert d == pytest.approx(brute, abs=2e-3)
        else:  # iç-içədir: girinti təxminidir, yalnız işarə yoxlanır
            assert d <= 0


def test_capsule_capsule_bruteforce():
    for _ in range(20):
        c1 = col.Capsule(RNG.uniform(-0.5, 0.5, 3), RNG.uniform(-0.5, 0.5, 3), 0.08)
        c2 = col.Capsule(RNG.uniform(-0.5, 0.5, 3), RNG.uniform(-0.5, 0.5, 3), 0.06)
        s = np.linspace(0, 1, 300)
        p1 = c1.a + s[:, None] * (c1.b - c1.a)
        p2 = c2.a + s[:, None] * (c2.b - c2.a)
        brute = np.min(np.linalg.norm(p1[:, None, :] - p2[None, :, :], axis=2)) - c1.r - c2.r
        assert col.capsule_capsule_dist(c1, c2) == pytest.approx(brute, abs=3e-3)


def test_plane_dist():
    c = col.Capsule(np.array([0.1, 0.2, 0.05]), np.array([0.1, 0.2, 0.3]), 0.04)
    assert col.capsule_plane_dist(c) == pytest.approx(0.01)
    c2 = col.Capsule(np.array([0.0, 0.0, 0.03]), np.array([0.0, 0.0, 0.1]), 0.04)
    assert col.capsule_plane_dist(c2) == pytest.approx(-0.01)


def test_arm_geoms_cover_urdf(model):
    """URDF-in hər toqquşma primitivinin səth nöqtələri qol həndəsələrinin içində olmalıdır."""
    poses = model.link_poses({})
    geoms = {}
    for name, g in col.arm_geoms(model, poses):
        geoms.setdefault(name, []).append(g)
    for name, T_l, shape in model.collisions():
        if name not in geoms:
            continue  # cədvəl və s. qola aid deyil
        T = poses[name] @ T_l
        if shape[0] == "cylinder":
            r, l = shape[1], shape[2]
            for z in (-l / 2, l / 2):
                for a in np.linspace(0, 2 * np.pi, 16):
                    p = T @ np.array([r * np.cos(a), r * np.sin(a), z, 1.0])
                    assert any(isinstance(g, col.Capsule) and
                               col.seg_seg_dist(p[:3], p[:3], g.a, g.b) <= g.r + 1e-6
                               for g in geoms[name])
        elif shape[0] == "box":
            h = 0.5 * np.asarray(shape[1])
            for sx in (-1, 1):
                for sy in (-1, 1):
                    for sz in (-1, 1):
                        p = T @ np.array([sx * h[0], sy * h[1], sz * h[2], 1.0])
                        assert any(isinstance(g, col.Box) and
                                   col._point_box_clearance(p[:3], g) <= 1e-6
                                   for g in geoms[name])

# ---------- qol kamerası (eye-in-hand) ----------

def test_arm_camera_in_urdf(model):
    assert OPT_FRAME_ARM in model.links


def test_look_candidates_aim(pp):
    target = np.array([0.75, -0.33, 0.0])
    cands = pp.look_candidates(target, np.zeros(6), obstacles=[])
    assert cands, "baxış pozası üçün IK tapılmadı"
    for cost, q, pos in cands[:5]:
        T_cam = pp.chain.fk(q) @ pp.T_tool_cam
        z = T_cam[:3, 2]
        d = np.linalg.norm(target - pos)
        assert d == pytest.approx(pp.look_dist, abs=1e-3)
        cos_a = float(z @ ((target - pos) / d))
        assert cos_a > 0.99, "kameranın optik Z oxu hədəfə yönəlməyib"


# ---------- çətin səhnədə planlaşdırma ----------

def _clearance_of_path(pp, plan, obstacles, phases):
    """Planın bütün nöqtələrini yoxla: hər seqment, hər nümunə ehtiyatı pozmamalıdır."""
    for seg, (g, carried) in zip(plan["A"] + plan["B"] + plan["C"], phases):
        for row in seg.q:
            qd = dict(zip(pp.chain.names, row))
            assert pp.clearance_at(qd, obstacles, g=g, carried=carried) >= -1e-9, \
                f"{seg.name}: maneəyə girir"


def test_hard_object_plan_collision_free(pp):
    pp.last_dets = HARD_DETS + [QUTU_CETIN]
    plan = pp.plan(QUTU_CETIN, np.array([0.50, 0.38]))
    assert plan["variant"] in ("üst", "əyili"), "yan yanaşma masaya sığmamalı idi"
    assert plan["transit"] != "vint keçid", "birbaşa keçid divarlara dəyməli idi"
    obstacles = col.obstacles_from_dets(pp.last_dets, skip=pp.det_index(QUTU_CETIN))
    phases = ([(plan["grip"]["open"], None)] * len(plan["A"])
              + [(plan["grip"]["close"], (QUTU_CETIN, plan["T"]["grasp"]))] * len(plan["B"])
              + [(plan["grip"]["release"], None)] * len(plan["C"]))
    _clearance_of_path(pp, plan, obstacles, phases)


def test_screw_transit_really_blocked(pp):
    """Ssenarinin mənası: birbaşa vint keçidi həqiqətən divara dəyir."""
    from robot_arm_manipulation import motion
    pp.last_dets = HARD_DETS + [QUTU_CETIN]
    plan = pp.plan(QUTU_CETIN, np.array([0.50, 0.38]))
    obstacles = col.obstacles_from_dets(pp.last_dets, skip=pp.det_index(QUTU_CETIN))
    q_lift = plan["B"][0].q[-1]
    seg = motion.cartesian_move(pp.chain, q_lift, plan["T"]["above"], "vint sınaq",
                                v_lin=pp.v_transit, vel_scale=pp.vel_scale, mode=pp.interp)
    assert not pp.seg_free(seg, obstacles, g=plan["grip"]["close"],
                           carried=(QUTU_CETIN, plan["T"]["grasp"])), \
        "vint keçidi maneəsizdir — ssenari dolanma tələb etmir"


def test_near_base_cylinder_plan(pp):
    """İş zonasının daxili kənarı: IK genişləndirilmiş toxumlarla həll tapmalıdır."""
    det = HARD_DETS[3]  # silindr_yaxin (0.55, -0.05)
    pp.last_dets = HARD_DETS
    plan = pp.plan(det, np.array([0.50, 0.38]))
    obstacles = col.obstacles_from_dets(pp.last_dets, skip=pp.det_index(det))
    phases = ([(plan["grip"]["open"], None)] * len(plan["A"])
              + [(plan["grip"]["close"], (det, plan["T"]["grasp"]))] * len(plan["B"])
              + [(plan["grip"]["release"], None)] * len(plan["C"]))
    _clearance_of_path(pp, plan, obstacles, phases)


def test_side_approach_rejected_for_low_object(pp):
    """Alçaq əşyada yandan yanaşma qolu masaya sıxır — IK həlləri masaya görə atılır."""
    pp.last_dets = HARD_DETS + [QUTU_CETIN]
    variants = pp.approach_variants(QUTU_CETIN)
    names = [v[0] for v in variants]
    assert "yan" in names and "üst" in names
    for v in variants:
        if v[0] == "yan":
            # yandan yanaşmanın ön-tutma pozası masaya sığmır
            assert not pp.solutions(v[1], np.zeros(6), obstacles=[]), \
                "yan yanaşmanın ön-tutma pozası masaya sığmamalı idi"
    assert pp.solutions(variants[0][1], np.zeros(6), obstacles=[]), \
        "üstdən yanaşmanın həlli olmalıdır"


# ---------- qavrayış: gizli əşya ----------

def _scene_prims():
    pkg = __file__.rsplit("/", 2)[0]
    scene = Scene(load_scene(pkg + "/config/scene_hard.yaml"))
    prims = [(o.T.copy(), o.primitive()) for o in scene.objects]
    prims += [(make_T(np.eye(3), [0.35, 0.0, -0.02]), ("box", np.array([1.6, 1.2, 0.04])))]
    return prims


def test_fixed_camera_sees_only_sliver(model):
    """Demonun əsası: arxa divar qutu_cetin-in yalnız kiçik bir PARÇASINI göstərir (ölçüsü səhv olur) —
    qol kamerasının yaxın baxışı dəqiq ölçü verir və tutma buna əsasən qurulur.
    (Tam gizlətmə biləyin radiusuna görə həndəsi cəhətdən mümkün deyil: bilək 53 mm ilə
    eyni görüş dəhlizini tutur; maneə tam örtsə, qol da sığmaz.)"""
    from robot_arm_manipulation.perception import PerceptionConfig, detect_objects
    prims = _scene_prims()
    intr = CameraIntrinsics(640, 480, 69.4)
    T_opt = model.link_poses({})[OPT_FRAME]
    depth, _ = DepthRenderer(intr, seed=1).render(T_opt, prims, noise=False)
    dets, info = detect_objects(depth, intr, T_opt, PerceptionConfig())
    near = [d for d in dets if np.linalg.norm(d.center[:2] - [0.75, -0.33]) < 0.05]
    # ya heç görünmür, ya da parça görünür — amma düzgün ölçüdə (60×40 mm) heç vaxt yox
    assert not any(d.width > 0.03 and d.length > 0.05 for d in near), \
        f"qutu_cetin sabit kameradan tam görünməməli idi: {[d.describe() for d in near]}"
    # divarlar və digər əşyalar görünür
    assert any(np.linalg.norm(d.center[:2] - [0.60, 0.20]) < 0.05 for d in dets)


def test_arm_camera_closeup_finds_hard_object(model, pp):
    """Qol kamerası yaxından baxanda gizli əşyanı dəqiq ölçür (real look_candidates boru xətti)."""
    from robot_arm_manipulation.perception import PerceptionConfig, detect_objects
    prims = _scene_prims()
    target = np.array([0.75, -0.33, 0.0])
    cands = pp.look_candidates(target, np.zeros(6), obstacles=[])
    assert cands, "baxış pozası üçün IK tapılmadı"
    intr = CameraIntrinsics(320, 240, 69.4)
    rend = DepthRenderer(intr, seed=2)
    found = None
    for cost, q, pos in cands[:3]:
        qd = dict(zip(pp.chain.names, q), gripper_finger=0.03)
        prims_q = [(model.link_poses(qd)[link] @ T, shape) for link, T, shape in model.visuals()] + prims
        T_opt = pp.chain.fk(q) @ pp.T_tool_cam
        depth, _ = rend.render(T_opt, prims_q, noise=True)
        dets, _ = detect_objects(depth, intr, T_opt, PerceptionConfig())
        near = [d for d in dets if np.linalg.norm(d.center - target) < 0.15 and d.height < 0.08]
        if near:
            found = min(near, key=lambda x: np.linalg.norm(x.center - target))
            break
    assert found is not None, "yaxın baxışda qutu_cetin tapılmadı"
    assert np.linalg.norm(found.center[:2] - target[:2]) < 0.02
    assert abs(found.length - 0.06) < 0.01 and abs(found.width - 0.04) < 0.01 and abs(found.height - 0.03) < 0.01
