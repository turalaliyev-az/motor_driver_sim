"""Lie qrupları SO(3), SE(3) və onların cəbrləri so(3), se(3).

Twist (burulma) vektoru  ξ = (ω, v) ∈ R⁶:  əvvəl fırlanma, sonra xətti hissə (Lynch & Park qaydası).
Hamısı numpy, 4×4 bircins matrislər.

  hat / vee        R³ <-> so(3),  R⁶ <-> se(3)
  exp_so3, log_so3 Rodriges düsturu; log π-yə yaxın bucaqda da dayanıqlıdır (kvaternion vasitəsilə)
  exp_se3, log_se3 qapalı düsturlar, kiçik bucaqda Teylor sırası
  adjoint          Ad_T: twist-i bir koordinat sistemindən digərinə keçirir
  interp_se3       SE(3) geodezik: T0·exp(s·log(T0⁻¹T1))  — vint (screw) hərəkəti
"""
import numpy as np

_EPS = 1e-9


def hat3(w):
    return np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])


def vee3(W):
    return np.array([W[2, 1], W[0, 2], W[1, 0]])


def hat6(xi):
    X = np.zeros((4, 4))
    X[:3, :3] = hat3(xi[:3])
    X[:3, 3] = xi[3:]
    return X


def vee6(X):
    return np.concatenate([vee3(X[:3, :3]), X[:3, 3]])


def _coeffs(th):
    """A = sinθ/θ, B = (1-cosθ)/θ², C = (θ-sinθ)/θ³ — kiçik θ üçün Teylor sırası."""
    if th < 1e-4:
        t2 = th * th
        return 1.0 - t2 / 6.0, 0.5 - t2 / 24.0, 1.0 / 6.0 - t2 / 120.0
    s, c = np.sin(th), np.cos(th)
    return s / th, (1.0 - c) / (th * th), (th - s) / (th ** 3)


def exp_so3(phi):
    th = np.linalg.norm(phi)
    A, B, _ = _coeffs(th)
    K = hat3(phi)
    return np.eye(3) + A * K + B * (K @ K)


def rot_to_quat(R):
    """Shepperd üsulu: (w, x, y, z), w >= 0."""
    tr = np.trace(R)
    q = np.empty(4)
    if tr > 0.0:
        s = 2.0 * np.sqrt(tr + 1.0)
        q[:] = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * np.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
        q[0] = (R[k, j] - R[j, k]) / s
        q[1 + i] = 0.25 * s
        q[1 + j] = (R[j, i] + R[i, j]) / s
        q[1 + k] = (R[k, i] + R[i, k]) / s
    if q[0] < 0.0:
        q = -q
    return q / np.linalg.norm(q)


def quat_to_rot(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def log_so3(R):
    q = rot_to_quat(R)
    n = np.linalg.norm(q[1:])
    if n < _EPS:
        return 2.0 * q[1:] / q[0]  # θ -> 0
    th = 2.0 * np.arctan2(n, q[0])  # [0, π]
    return th * q[1:] / n


def exp_se3(xi):
    phi, rho = xi[:3], xi[3:]
    th = np.linalg.norm(phi)
    A, B, C = _coeffs(th)
    K = hat3(phi)
    K2 = K @ K
    T = np.eye(4)
    T[:3, :3] = np.eye(3) + A * K + B * K2
    T[:3, 3] = (np.eye(3) + B * K + C * K2) @ rho
    return T


def log_se3(T):
    phi = log_so3(T[:3, :3])
    th = np.linalg.norm(phi)
    K = hat3(phi)
    if th < 1e-4:
        d = 1.0 / 12.0 + th * th / 720.0
    else:
        A, B, _ = _coeffs(th)
        d = (1.0 - A / (2.0 * B)) / (th * th)
    Vinv = np.eye(3) - 0.5 * K + d * (K @ K)
    return np.concatenate([phi, Vinv @ T[:3, 3]])


def inv_se3(T):
    R, p = T[:3, :3], T[:3, 3]
    Ti = np.eye(4)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ p
    return Ti


def adjoint(T):
    R, p = T[:3, :3], T[:3, 3]
    Ad = np.zeros((6, 6))
    Ad[:3, :3] = R
    Ad[3:, 3:] = R
    Ad[3:, :3] = hat3(p) @ R
    return Ad


def make_T(R=None, p=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if p is not None:
        T[:3, 3] = p
    return T


def rpy_to_rot(r, p, y):
    """URDF qaydası: R = Rz(y)·Ry(p)·Rx(r)."""
    return exp_so3(np.array([0, 0, y])) @ exp_so3(np.array([0, p, 0])) @ exp_so3(np.array([r, 0, 0]))


def interp_se3(T0, T1, s):
    """SE(3) geodezik (vint hərəkəti). s ∈ [0, 1]."""
    return T0 @ exp_se3(s * log_se3(inv_se3(T0) @ T1))


def interp_decoupled(T0, T1, s):
    """Mövqe düz xətt boyunca, oriyentasiya SO(3) geodezik boyunca (R³ × SO(3))."""
    R = T0[:3, :3] @ exp_so3(s * log_so3(T0[:3, :3].T @ T1[:3, :3]))
    return make_T(R, (1.0 - s) * T0[:3, 3] + s * T1[:3, 3])


def pose_error(T, Td):
    """(mövqe xətası, m; bucaq xətası, rad)"""
    return float(np.linalg.norm(T[:3, 3] - Td[:3, 3])), float(np.linalg.norm(log_so3(T[:3, :3].T @ Td[:3, :3])))


def yaw_of(R):
    """Fırlanmanın üfüqi müstəviyə proyeksiyası: x oxunun azimutu."""
    return float(np.arctan2(R[1, 0], R[0, 0]))
