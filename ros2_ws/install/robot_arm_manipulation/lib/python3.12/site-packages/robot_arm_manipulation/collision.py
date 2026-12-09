"""Qolun maneələrlə toqquşmasının yoxlanması: kapsul və qutu (OBB) modelləri.

Qolun hər linki URDF <collision> primitivlərindən həndəsəyə çevrilir:
  * silindr -> kapsul (ox boyu seqment + radius): dəqiq, analitik
  * qutu    -> OBB (mərkəz + yarım ölçülər): növbəli proyeksiya ilə analitik
  * kürə    -> sıfır uzunluqlu kapsul
Əşyalar (Detection) qutu (yaw-lu OBB) və ya silindr (şaquli kapsul); masa z >= 0 yarım-fəzasıdır.

Məsafələr səthdən səthədir: müsbət = boşluq, mənfi = girinti (təxmini dərinlik — yalnız jurnal üçün,
planlaşdırmada "ehtiyatdan kiçikdirsə rədd et" qaydası işləyir).

Niyə kürə deyil, kapsul: silindrik linkin oxu boyunca kürələr düzmək ya boşluq buraxır, ya da
yüzlərlə kürə tələb edir; kapsul isə silindri dəqiq örtür və məsafəsi qapalı düsturla hesablanır.
"""
from dataclasses import dataclass

import numpy as np

from .lie import exp_so3, inv_se3, make_T


@dataclass
class Capsule:
    a: np.ndarray  # seqmentin başlanğıcı (dünya)
    b: np.ndarray  # sonu
    r: float       # radius


@dataclass
class Box:
    T: np.ndarray     # mərkəz + oriyentasiya (4×4, dünya)
    half: np.ndarray  # yarım ölçülər (3,)


@dataclass
class Obstacle:
    name: str
    geom: object  # Capsule | Box


# ---------------- əsas həndəsi məsafələr ----------------

def _closest_on_segment(p, a, b):
    ab = b - a
    t = float(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-12))
    return a + np.clip(t, 0.0, 1.0) * ab


def seg_seg_dist(a0, a1, b0, b1):
    """İki seqment arasındakı ən qısa məsafə (Ericson, Real-Time Collision Detection)."""
    d1, d2, r = a1 - a0, b1 - b0, a0 - b0
    a = float(np.dot(d1, d1))
    e = float(np.dot(d2, d2))
    f = float(np.dot(d2, r))
    if a <= 1e-12 and e <= 1e-12:
        return float(np.linalg.norm(r))
    if a <= 1e-12:
        t = np.clip(f / e, 0.0, 1.0)
        return float(np.linalg.norm(a0 - (b0 + d2 * t)))
    c = float(np.dot(d1, r))
    if e <= 1e-12:
        s = np.clip(-c / a, 0.0, 1.0)
        return float(np.linalg.norm((a0 + d1 * s) - b0))
    b = float(np.dot(d1, d2))
    denom = a * e - b * b
    s = 0.0 if denom <= 1e-12 else float(np.clip((b * f - c * e) / denom, 0.0, 1.0))
    t = (b * s + f) / e
    if t < 0.0:
        t = 0.0
        s = float(np.clip(-c / a, 0.0, 1.0))
    elif t > 1.0:
        t = 1.0
        s = float(np.clip((b - c) / a, 0.0, 1.0))
    return float(np.linalg.norm((a0 + d1 * s) - (b0 + d2 * t)))


def capsule_capsule_dist(c1: Capsule, c2: Capsule):
    return seg_seg_dist(c1.a, c1.b, c2.a, c2.b) - c1.r - c2.r


def _point_box_clearance(p, box: Box):
    """Nöqtədən OBB səthinə qədər məsafə (içəridədirsə mənfi: sərhədə ən qısa yol)."""
    q = box.T[:3, :3].T @ (p - box.T[:3, 3])
    h = box.half
    d = float(np.linalg.norm(np.maximum(np.abs(q) - h, 0.0)))
    if d > 1e-9:
        return d
    return -float(np.min(h - np.abs(q)))


def capsule_box_dist(c: Capsule, box: Box, iters=16):
    """Kapsul seqmenti ilə OBB arasında məsafə: növbəli proyeksiya (iki qabarıq çoxluq -> yığılır)."""
    R = box.T[:3, :3].T
    p0 = R @ (c.a - box.T[:3, 3])
    p1 = R @ (c.b - box.T[:3, 3])
    h = box.half
    q = p0.copy()
    pc = None
    for _ in range(iters):
        pc = np.clip(q, -h, h)
        q = _closest_on_segment(pc, p0, p1)
    d = float(np.linalg.norm(pc - q))
    if d > 1e-9:
        return d - c.r
    # seqment qutunun içindədir: girinti təxmini = radius + sərhədə ən qısa məsafə
    return -(float(np.min(h - np.abs(q))) + c.r)


def _box_sample_points(box: Box):
    """OBB-nin 8 küncü + 6 üz mərkəzi (qutu-qutu təxmini üçün)."""
    h = box.half
    corners = np.array([[x * h[0], y * h[1], z * h[2]] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
    faces = np.array([[x * h[0], y * h[1], z * h[2]] for x, y, z in
                      ((0, 0, 1), (0, 0, -1), (0, 1, 0), (0, -1, 0), (1, 0, 0), (-1, 0, 0))])
    P = np.vstack([corners, faces]) @ box.T[:3, :3].T + box.T[:3, 3]
    return P


def box_box_dist(a: Box, b: Box):
    """Qutu-qutu təxmini: kiçik qutunun künc/üz nöqtələrindən böyüyünə ən pis məsafə."""
    d = min(min(_point_box_clearance(p, b) for p in _box_sample_points(a)),
            min(_point_box_clearance(p, a) for p in _box_sample_points(b)))
    return float(d)


def capsule_plane_dist(c: Capsule, n=(0.0, 0.0, 1.0), d=0.0):
    """Kapsul səthindən n·x + d >= 0 yarım-fəzasına qədər məsafə (masa: z >= 0)."""
    z_min = min(float(n @ c.a), float(n @ c.b)) + d
    return z_min - c.r


# ---------------- qol və əşya modelləri ----------------

_ARM_PREFIXES = ("base_link", "link_", "tool0", "finger_")


def arm_geoms(model, poses):
    """Qolun dünya çərçivəsində həndəsələri: [(link adı, Capsule|Box)] — URDF <collision>-dan.

    poses: model.link_poses(q) nəticəsi (q tam lüğətdir: oynaqlar + gripper_finger).
    """
    out = []
    for name, T_l, shape in model.collisions():
        if not name.startswith(_ARM_PREFIXES):
            continue
        T = poses[name] @ T_l
        if shape[0] == "cylinder":
            r, l = shape[1], shape[2]
            z = T[:3, 2]
            out.append((name, Capsule(T[:3, 3] - z * l / 2, T[:3, 3] + z * l / 2, r)))
        elif shape[0] == "box":
            out.append((name, Box(T, 0.5 * np.asarray(shape[1]))))
        else:
            out.append((name, Capsule(T[:3, 3], T[:3, 3], float(shape[1]))))
    return out


def detection_geom(det):
    """Detection -> Capsule (silindr) və ya Box (qutu)."""
    center = np.asarray(det.center, float)
    if det.shape == "cylinder":
        h = det.height
        return Capsule(center - [0, 0, h / 2], center + [0, 0, h / 2], det.width / 2)
    T = make_T(exp_so3([0.0, 0.0, det.yaw]), center)
    return Box(T, np.array([det.length, det.width, det.height]) / 2)


def obstacles_from_dets(dets, skip=-1):
    """Bütün aşkarlanan əşyalar maneə kimi; skip indeksli (hədəf) çıxarılır."""
    return [Obstacle(f"əşya {i}", detection_geom(d)) for i, d in enumerate(dets) if i != skip]


def carried_geom(det, T_grasp, T_tool):
    """Tutulmuş əşyanın cari alət pozasında həndəsəsi (tranzitdə toqquşma yoxlaması üçün).

    T_grasp: tutma anındakı planlaşdırılmış alət pozası, T_tool: cari alət pozası.
    """
    T_det = make_T(exp_so3([0.0, 0.0, det.yaw]), np.asarray(det.center, float))
    M = T_tool @ inv_se3(T_grasp) @ T_det
    g = detection_geom(det)
    if isinstance(g, Box):
        return Obstacle("daşınan əşya", Box(M, g.half))
    mid = (g.a + g.b) / 2
    off = M[:3, :3] @ (mid - g.a)
    a = M[:3, 3] - off
    return Obstacle("daşınan əşya", Capsule(a, a + M[:3, :3] @ (g.b - g.a), g.r))


def arm_clearance(geoms, obstacles, table_margin=None, margin=0.0):
    """Qol həndəsələrinin maneələrə ən kiçik səth məsafəsi, ehtiyatlar çıxılmaqla.

    geoms: arm_geoms(...) nəticəsi; obstacles: Obstacle siyahısı; margin: bütün maneələrə ehtiyat;
    table_margin: masaya (z >= 0) ehtiyat (None = masanı yoxlama). Mənfi nəticə = ehtiyat pozulub.
    """
    worst = np.inf
    for name, g in geoms:
        if table_margin is not None and isinstance(g, Capsule):
            worst = min(worst, capsule_plane_dist(g) - table_margin)
        for o in obstacles:
            worst = min(worst, geom_dist(g, o.geom) - margin)
    return float(worst)

    z_min = min(float(n @ c.a), float(n @ c.b)) + d
    return z_min - c.r


def geom_dist(g1, g2):
    if isinstance(g1, Capsule) and isinstance(g2, Capsule):
        return capsule_capsule_dist(g1, g2)
    if isinstance(g1, Capsule) and isinstance(g2, Box):
        return capsule_box_dist(g1, g2)
    if isinstance(g1, Box) and isinstance(g2, Capsule):
        return capsule_box_dist(g2, g1)
    return box_box_dist(g1, g2)


def geom_aabb(g):
    """Həndəsənin dünya AABB-si: (lo, hi). Sürətli uzaq-cüt süzgəci üçün."""
    if isinstance(g, Capsule):
        lo = np.minimum(g.a, g.b) - g.r
        hi = np.maximum(g.a, g.b) + g.r
        return lo, hi
    R = np.abs(g.T[:3, :3])
    ext = R @ g.half
    return g.T[:3, 3] - ext, g.T[:3, 3] + ext


def aabb_overlap(a, b):
    return bool(np.all(a[0] <= b[1]) and np.all(b[0] <= a[1]))
