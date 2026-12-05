"""Dərinlik kamerası simulyatoru: pinhole kamera + şüa izləmə (numpy, GPU-suz).

Hər piksel üçün optik çərçivədə istiqamət d = ((u-cx)/fx, (v-cy)/fy, 1). d-nin z komponenti 1
olduğundan kəsişmə parametri t birbaşa dərinlikdir (z), ROS depth şəklinin tələb etdiyi kimi.

Primitivlər öz yerli çərçivələrində kəsilir (URDF vizualları ilə eyni): box, cylinder (Z oxu), sphere.
Hər primitiv əvvəlcə əhatə sferası ilə süzülür: yalnız ona dəyən şüalar dəqiq hesablanır.

Sensor modeli (RealSense D435-ə yaxın): σ(z) = 1 mm + 1.5 mm·z², 1 mm kvantlama,
diapazon 0.15–3 m, kiçik ehtimalla boş piksellər. Boş piksel = 0 (REP 118).
"""
from dataclasses import dataclass

import numpy as np


@dataclass
class CameraIntrinsics:
    width: int = 640
    height: int = 480
    hfov_deg: float = 69.4

    @property
    def fx(self):
        return (self.width / 2.0) / np.tan(np.radians(self.hfov_deg) / 2.0)

    @property
    def fy(self):
        return self.fx

    @property
    def cx(self):
        return (self.width - 1) / 2.0

    @property
    def cy(self):
        return (self.height - 1) / 2.0

    def K(self):
        return np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1.0]])

    def ray_dirs(self):
        u, v = np.meshgrid(np.arange(self.width), np.arange(self.height))
        d = np.stack([(u - self.cx) / self.fx, (v - self.cy) / self.fy, np.ones_like(u, float)], axis=-1)
        return d.reshape(-1, 3)


def _box(o, d, half):
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / np.where(np.abs(d) < 1e-12, 1e-12, d)
        t1 = (-half - o) * inv
        t2 = (half - o) * inv
    tmin = np.max(np.minimum(t1, t2), axis=1)
    tmax = np.min(np.maximum(t1, t2), axis=1)
    hit = (tmax >= tmin) & (tmin > 1e-6)
    return np.where(hit, tmin, np.inf)


def _cylinder(o, d, r, l):
    h = l / 2.0
    out = np.full(len(d), np.inf)
    a = d[:, 0] ** 2 + d[:, 1] ** 2
    b = 2.0 * (o[0] * d[:, 0] + o[1] * d[:, 1])
    c = o[0] ** 2 + o[1] ** 2 - r * r
    disc = b * b - 4.0 * a * c
    ok = (disc >= 0.0) & (a > 1e-12)
    with np.errstate(invalid="ignore", divide="ignore"):
        ts = (-b - np.sqrt(np.where(ok, disc, 0.0))) / (2.0 * np.where(ok, a, 1.0))
    z = o[2] + ts * d[:, 2]
    side = ok & (ts > 1e-6) & (np.abs(z) <= h)
    out = np.where(side, ts, out)
    for zc in (-h, h):
        with np.errstate(divide="ignore", invalid="ignore"):
            tc = (zc - o[2]) / np.where(np.abs(d[:, 2]) < 1e-12, 1e-12, d[:, 2])
        x = o[0] + tc * d[:, 0]
        y = o[1] + tc * d[:, 1]
        cap = (tc > 1e-6) & (x * x + y * y <= r * r)
        out = np.where(cap & (tc < out), tc, out)
    return out


def _sphere(o, d, r):
    a = np.einsum("ij,ij->i", d, d)
    b = 2.0 * (d @ o)
    c = o @ o - r * r
    disc = b * b - 4 * a * c
    ok = disc >= 0
    t = (-b - np.sqrt(np.where(ok, disc, 0.0))) / (2 * a)
    return np.where(ok & (t > 1e-6), t, np.inf)


def bounding_radius(shape):
    kind = shape[0]
    if kind == "box":
        return 0.5 * float(np.linalg.norm(shape[1]))
    if kind == "cylinder":
        return float(np.hypot(shape[1], shape[2] / 2.0))
    return float(shape[1])


class DepthRenderer:
    def __init__(self, intr: CameraIntrinsics, seed=0):
        self.intr = intr
        self.d_opt = intr.ray_dirs()  # N × 3, optik çərçivə
        self.rng = np.random.default_rng(seed)

    def render(self, T_world_opt, prims, noise=True):
        """prims: [(T_world_prim 4×4, shape)] -> dərinlik (H×W, metr, 0 = yoxdur), id xəritəsi."""
        R, o = T_world_opt[:3, :3], T_world_opt[:3, 3]
        D = self.d_opt @ R.T  # dünya çərçivəsində istiqamətlər (z_opt = 1 normallaşdırması saxlanır)
        DD = np.einsum("ij,ij->i", D, D)
        depth = np.full(len(D), np.inf)
        ids = np.full(len(D), -1, dtype=np.int32)
        for k, (Tp, shape) in enumerate(prims):
            pc = Tp[:3, 3] - o
            rho = bounding_radius(shape)
            tc = (D @ pc) / DD
            dist2 = pc @ pc - tc * tc * DD
            m = (dist2 <= rho * rho) & (tc > -rho)
            if not np.any(m):
                continue
            idx = np.nonzero(m)[0]
            Rp = Tp[:3, :3]
            ol = Rp.T @ (o - Tp[:3, 3])
            dl = D[idx] @ Rp
            kind = shape[0]
            if kind == "box":
                t = _box(ol, dl, 0.5 * np.asarray(shape[1]))
            elif kind == "cylinder":
                t = _cylinder(ol, dl, shape[1], shape[2])
            else:
                t = _sphere(ol, dl, shape[1])
            closer = t < depth[idx]
            depth[idx[closer]] = t[closer]
            ids[idx[closer]] = k
        H, W = self.intr.height, self.intr.width
        z = depth.copy()
        valid = np.isfinite(z) & (z > 0.15) & (z < 3.0)
        if noise:
            sigma = 0.001 + 0.0015 * z[valid] ** 2
            z[valid] += self.rng.normal(size=sigma.shape) * sigma
            z[valid] = np.round(z[valid] * 1000.0) / 1000.0  # 1 mm
            drop = self.rng.random(len(z)) < 0.003
            valid &= ~drop
        z[~valid] = 0.0
        ids[~valid] = -1
        return z.reshape(H, W), ids.reshape(H, W)


def backproject(depth, intr: CameraIntrinsics, stride=1):
    """Dərinlik şəkli -> optik çərçivədə nöqtələr (M × 3), yalnız etibarlı piksellər."""
    z = depth[::stride, ::stride]
    v, u = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
    m = z > 0
    z = z[m]
    x = (u[m] - intr.cx) * z / intr.fx
    y = (v[m] - intr.cy) * z / intr.fy
    return np.stack([x, y, z], axis=1)
