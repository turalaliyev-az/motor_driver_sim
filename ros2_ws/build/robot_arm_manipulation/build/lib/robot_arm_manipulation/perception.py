"""Dərinlik şəklindən masadakı əşyaların tapılması (yalnız həndəsə, rəng yoxdur).

  1. Geri proyeksiya: piksel (u, v, z) -> optik çərçivədə nöqtə -> dünya (kamera TF-i URDF-dən)
  2. İş sahəsi kəsimi və robotun gövdəsinin çıxarılması
  3. RANSAC ilə masa müstəvisi n·x + d = 0, sonra SVD ilə dəqiqləşdirmə
  4. Müstəvidən yuxarıdakı nöqtələr -> Evklid klasterləşdirmə (k-d ağacı + qoşulu komponentlər)
  5. Hər klaster: üst səth nöqtələri -> qabarıq örtük -> minimal sahəli düzbucaqlı
     (rotating calipers: optimal düzbucaqlının bir tərəfi örtüyün bir tərəfi ilə üst-üstə düşür)
     Forma: örtük sahəsi / düzbucaqlı sahəsi ≈ 1 qutu, ≈ π/4 silindr.
"""
from dataclasses import dataclass

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import ConvexHull, cKDTree

from .raycast import backproject


@dataclass
class Detection:
    center: np.ndarray   # dünya, əşyanın həndəsi mərkəzi (m)
    yaw: float           # uzun oxun azimutu, (-π/2, π/2]
    length: float        # uzun tərəf (m)
    width: float         # qısa tərəf (m)
    height: float        # masadan hündürlük (m)
    shape: str           # "box" | "cylinder"
    n_points: int
    fill: float          # örtük / düzbucaqlı sahə nisbəti
    points: np.ndarray = None  # klaster nöqtələri (dünya), vizual üçün

    def short_axis(self):
        return np.array([-np.sin(self.yaw), np.cos(self.yaw), 0.0])

    def describe(self):
        return (f"{self.shape:8s} mərkəz ({self.center[0]:.3f}, {self.center[1]:.3f}) m, "
                f"yaw {np.degrees(self.yaw):6.1f}°, ölçü {self.length * 1e3:.0f}×{self.width * 1e3:.0f}×"
                f"{self.height * 1e3:.0f} mm, {self.n_points} nöqtə")


@dataclass
class PerceptionConfig:
    roi_min: tuple = (0.18, -0.48, -0.04)
    roi_max: tuple = (0.88, 0.48, 0.20)
    base_radius: float = 0.20       # robotun bazası ətrafı (m)
    plane_tol: float = 0.004        # RANSAC inlier məsafəsi
    plane_max_tilt: float = 25.0    # dərəcə: müstəvi namizədi masadan bu qədər meyl edə bilər.
                                    # Hündür maneələrin şaquli üzləri masadan daha çox piksel tutanda
                                    # RANSAC-ı aldatmasın deyə (qravitasiya prioru).
    ransac_iters: int = 150
    min_height: float = 0.008       # müstəvidən bu qədər yuxarı = əşya
    cluster_radius: float = 0.012
    min_cluster: int = 40
    top_band: float = 0.008         # üst səth: maks hündürlükdən bu qədər aşağı
    stride: int = 1


def fit_plane_ransac(P, tol, iters, rng, max_tilt_deg=25.0):
    inl_best = None
    cos_min = np.cos(np.radians(max_tilt_deg))
    N = len(P)
    for _ in range(iters):
        a, b, c = P[rng.choice(N, 3, replace=False)]
        n = np.cross(b - a, c - a)
        nn = np.linalg.norm(n)
        if nn < 1e-9:
            continue
        n /= nn
        if n[2] < 0:
            n = -n
        if n[2] < cos_min:
            continue  # şaquliyə yaxın müstəvi (divar üzü) — masa deyil
        inl = np.abs((P - a) @ n) < tol
        if inl_best is None or inl.sum() > inl_best.sum():
            inl_best = inl
    if inl_best is None:
        return None
    # SVD dəqiqləşdirmə: inlier-lərin ən kiçik məxsusi vektoru
    Q = P[inl_best]
    c = Q.mean(axis=0)
    _, _, Vt = np.linalg.svd(Q - c, full_matrices=False)
    n = Vt[-1]
    if n[2] < 0:
        n = -n
    return n, -float(n @ c), inl_best


def min_area_rect(xy):
    """Qabarıq örtük + rotating calipers. Qaytarır: (mərkəz xy, bucaq, (uzun, qısa), örtük sahəsi)."""
    hull = ConvexHull(xy)
    H = xy[hull.vertices]
    edges = np.diff(np.vstack([H, H[:1]]), axis=0)
    angles = np.unique(np.mod(np.arctan2(edges[:, 1], edges[:, 0]), np.pi / 2))
    best = None
    for a in angles:
        c, s = np.cos(a), np.sin(a)
        R = np.array([[c, s], [-s, c]])  # dünya -> düzbucaqlı oxları
        P = H @ R.T
        mn, mx = P.min(axis=0), P.max(axis=0)
        area = float(np.prod(mx - mn))
        if best is None or area < best[0]:
            ctr = R.T @ ((mn + mx) / 2)
            best = (area, ctr, a, mx - mn)
    _, ctr, a, ext = best
    if ext[1] > ext[0]:  # uzun tərəf birinci
        a += np.pi / 2
        ext = ext[::-1]
    a = (a + np.pi / 2) % np.pi - np.pi / 2  # (-π/2, π/2]
    return ctr, float(a), (float(ext[0]), float(ext[1])), float(hull.volume)


def robust_rect(uv, q=(1, 99)):
    """Minimal sahəli düzbucaqlı, amma ölçü kvantillərlə (küylü kənar nöqtələrə davamlı).
    Bucaq [0, 90°) üzrə: əvvəl 1° addımla, sonra ən yaxşının ətrafında 0.1° addımla."""
    def area(a):
        c, s = np.cos(a), np.sin(a)
        pl, pw = uv @ np.array([c, s]), uv @ np.array([-s, c])
        (l0, l1), (w0, w1) = np.percentile(pl, q), np.percentile(pw, q)
        return (l1 - l0) * (w1 - w0), (l0, l1, w0, w1)
    coarse = np.radians(np.arange(0.0, 90.0, 1.0))
    a0 = coarse[int(np.argmin([area(a)[0] for a in coarse]))]
    fine = a0 + np.radians(np.arange(-1.0, 1.01, 0.1))
    a = fine[int(np.argmin([area(x)[0] for x in fine]))]
    _, (l0, l1, w0, w1) = area(a)
    ax_l = np.array([np.cos(a), np.sin(a)])
    ax_w = np.array([-ax_l[1], ax_l[0]])
    L, W = l1 - l0, w1 - w0
    ctr = ax_l * (l0 + l1) / 2 + ax_w * (w0 + w1) / 2
    if W > L:
        a += np.pi / 2
        L, W = W, L
    a = (a + np.pi / 2) % np.pi - np.pi / 2
    return ctr, float(a), (float(L), float(W))


def detect_objects(depth, intr, T_world_opt, cfg: PerceptionConfig = PerceptionConfig(), rng=None):
    """Qaytarır: (detections, info dict)."""
    rng = rng or np.random.default_rng(0)
    P_opt = backproject(depth, intr, cfg.stride)
    P = P_opt @ T_world_opt[:3, :3].T + T_world_opt[:3, 3]
    lo, hi = np.array(cfg.roi_min), np.array(cfg.roi_max)
    m = np.all((P >= lo) & (P <= hi), axis=1) & (np.hypot(P[:, 0], P[:, 1]) > cfg.base_radius)
    P = P[m]
    info = {"n_valid": int(len(P_opt)), "n_roi": int(len(P))}
    if len(P) < 100:
        return [], info

    n, d, inl = fit_plane_ransac(P, cfg.plane_tol, cfg.ransac_iters, rng, cfg.plane_max_tilt)
    if n is None:
        info.update(n_plane=0)
        return [], info
    h = P @ n + d
    info.update(plane_n=n, plane_d=d, n_plane=int(inl.sum()),
                plane_rms=float(np.sqrt(np.mean(h[inl] ** 2))))
    A = P[h > cfg.min_height]
    hA = h[h > cfg.min_height]
    if len(A) < cfg.min_cluster:
        return [], info

    tree = cKDTree(A)
    pairs = tree.query_pairs(cfg.cluster_radius, output_type="ndarray")
    g = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(len(A), len(A)))
    n_comp, labels = connected_components(g, directed=False)

    # müstəvi koordinatları: e1, e2 müstəvidə, n normal
    e1 = np.cross(n, [0, 1.0, 0]); e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)
    dets = []
    for k in range(n_comp):
        idx = labels == k
        if idx.sum() < cfg.min_cluster:
            continue
        C, hC = A[idx], hA[idx]
        # üst səthin hündürlüyü: yuxarı zolağın medianı (küyə davamlı; maksimum küylə yuxarı sürüşür)
        top = float(np.median(hC[hC > np.percentile(hC, 95) - 0.012]))
        T_ = C[np.abs(hC - top) < cfg.top_band]
        if len(T_) < 10:
            continue
        uv = np.stack([T_ @ e1, T_ @ e2], axis=1)
        try:
            _, _, (Lh, Wh), hull_area = min_area_rect(uv)  # forma üçün: örtük / düzbucaqlı
        except Exception:
            continue
        fill = hull_area / max(Lh * Wh, 1e-9)
        ctr, ang, (L, W) = robust_rect(uv)
        shape = "cylinder" if (fill < 0.88 and W / max(L, 1e-9) > 0.85) else "box"
        # müstəvi koordinatlarından dünyaya: mərkəz hündürlüyün yarısında
        p_plane = ctr[0] * e1 + ctr[1] * e2 - d * n
        center = p_plane + n * (top / 2.0)
        axis = np.cos(ang) * e1 + np.sin(ang) * e2
        yaw = float(np.arctan2(axis[1], axis[0]))
        yaw = (yaw + np.pi / 2) % np.pi - np.pi / 2
        dets.append(Detection(center, yaw, L, W, top, shape, int(idx.sum()), float(fill), C))
    dets.sort(key=lambda x: x.center[0])
    return dets, info
