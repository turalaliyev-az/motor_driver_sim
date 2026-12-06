"""Lie qrupları SO(3), SE(3) və onların cəbrləri so(3), se(3).

Twist (burulma) vektoru  ξ = (ω, v) ∈ R⁶:  əvvəl fırlanma, sonra xətti hissə (Lynch & Park qaydası).
Hamısı numpy, 4×4 bircins matrislər.

  hat / vee        R³ <-> so(3),  R⁶ <-> se(3)
  exp_so3, log_so3 Rodriges düsturu; log π-yə yaxın bucaqda da dayanıqlıdır (kvaternion vasitəsilə)
  exp_se3, log_se3 qapalı düsturlar, kiçik bucaqda Teylor sırası
  adjoint          Ad_T: twist-i bir koordinat sistemindən digərinə keçirir
  ad, bracket      kiçik adjoint və Lie mötərizəsi (kommutator): [ξ₁, ξ₂] = ad(ξ₁)·ξ₂
  jl_*, jr_*       sol / sağ Yakobianlar və tərsləri (SO(3), SE(3))
  bch              log(exp(a)·exp(b)) — Beyker–Kempbell–Hausdorf sırası, 4-cü tərtib
  interp_se3       SE(3) geodezik: T0·exp(s·log(T0⁻¹T1))  — vint (screw) hərəkəti

Yakobianların mənası (δ kiçik):
  exp(ξ + δ) ≈ exp(Jl(ξ)·δ)·exp(ξ),    log(exp(δ)·exp(ξ)) ≈ ξ + Jl⁻¹(ξ)·δ
  exp(ξ + δ) ≈ exp(ξ)·exp(Jr(ξ)·δ),    log(exp(ξ)·exp(δ)) ≈ ξ + Jr⁻¹(ξ)·δ
  Jl(ξ) = Σ adⁿ/(n+1)! = Ad(exp ξ)·Jr(ξ),   Jr(ξ) = Jl(−ξ)
Qrup kommutativ deyil, ona görə soldan və sağdan vurma fərqlidir: bu fərqi ad (kommutator) daşıyır.

C (float32) versiyası: firmware/kin/lie.{h,c} — eyni qaydalar, eyni adlar.
"""
from math import factorial

import numpy as np

_EPS = 1e-9

# Kiçik bucaqda (θ < _SMALL) Teylor sırası, böyükdə qapalı düstur. Qapalı düsturlarda ixtisar (cancellation)
# xətası ~eps/θ⁴-dir. 0.25 sərhədində hər iki tərəfin xətası double üçün ~1e-13-dən kiçikdir.
_SMALL = 0.25
_N_TERMS = 6
# Σ cₖ·θ²ᵏ əmsalları
_SER_A = tuple((-1) ** k / factorial(2 * k + 1) for k in range(_N_TERMS))           # sinθ/θ
_SER_B = tuple((-1) ** k / factorial(2 * k + 2) for k in range(_N_TERMS))           # (1−cosθ)/θ²
_SER_C = tuple((-1) ** k / factorial(2 * k + 3) for k in range(_N_TERMS))           # (θ−sinθ)/θ³
_SER_C2 = tuple((-1) ** k / factorial(2 * k + 4) for k in range(_N_TERMS))          # (θ²+2cosθ−2)/(2θ⁴)
_SER_C3 = tuple((-1) ** k * (k + 1) / factorial(2 * k + 5) for k in range(_N_TERMS))  # (2θ−3sinθ+θcosθ)/(2θ⁵)
_BERN = (1 / 6, 1 / 30, 1 / 42, 1 / 30, 5 / 66, 691 / 2730)                        # |B₂ₙ|
_SER_D = tuple(_BERN[n] / factorial(2 * n + 2) for n in range(_N_TERMS))            # (1 − (θ/2)·ctg(θ/2))/θ²


def _poly(t2, c):
    s = 0.0
    for ck in reversed(c):
        s = s * t2 + ck
    return s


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
    if th < _SMALL:
        t2 = th * th
        return _poly(t2, _SER_A), _poly(t2, _SER_B), _poly(t2, _SER_C)
    s, c = np.sin(th), np.cos(th)
    return s / th, (1.0 - c) / (th * th), (th - s) / (th ** 3)


def _coeff_d(th):
    """d = (1 − (θ/2)·ctg(θ/2))/θ²: Jl⁻¹ = I − ½K + d·K². θ = 2π-də Yakobian cırlaşır."""
    if th < _SMALL:
        return _poly(th * th, _SER_D)
    h = 0.5 * th
    return (1.0 - h * np.cos(h) / np.sin(h)) / (th * th)


def _coeffs_q(th):
    """SE(3) Yakobianının Q blokunun əmsalları: (θ−sinθ)/θ³, (θ²+2cosθ−2)/(2θ⁴), (2θ−3sinθ+θcosθ)/(2θ⁵)."""
    if th < _SMALL:
        t2 = th * th
        return _poly(t2, _SER_C), _poly(t2, _SER_C2), _poly(t2, _SER_C3)
    s, c = np.sin(th), np.cos(th)
    t2 = th * th
    return (th - s) / (t2 * th), (t2 + 2.0 * c - 2.0) / (2.0 * t2 * t2), (2.0 * th - 3.0 * s + th * c) / (2.0 * t2 * t2 * th)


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


def jl_so3(phi):
    """SO(3) sol Yakobianı: I + B·K + C·K² (= exp_se3-dəki V matrisi)."""
    _, B, C = _coeffs(np.linalg.norm(phi))
    K = hat3(phi)
    return np.eye(3) + B * K + C * (K @ K)


def jr_so3(phi):
    return jl_so3(-np.asarray(phi))


def jl_so3_inv(phi):
    K = hat3(phi)
    return np.eye(3) - 0.5 * K + _coeff_d(np.linalg.norm(phi)) * (K @ K)


def jr_so3_inv(phi):
    return jl_so3_inv(-np.asarray(phi))


def exp_se3(xi):
    phi, rho = xi[:3], xi[3:]
    T = np.eye(4)
    T[:3, :3] = exp_so3(phi)
    T[:3, 3] = jl_so3(phi) @ rho
    return T


def log_se3(T):
    phi = log_so3(T[:3, :3])
    return np.concatenate([phi, jl_so3_inv(phi) @ T[:3, 3]])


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


def ad(xi):
    """Kiçik adjoint: ad(ξ₁)·ξ₂ = [ξ₁, ξ₂] = (ω₁×ω₂, ω₁×v₂ + v₁×ω₂). Ad(exp(ξ)) = exp(ad(ξ))."""
    a = np.zeros((6, 6))
    W = hat3(xi[:3])
    a[:3, :3] = W
    a[3:, 3:] = W
    a[3:, :3] = hat3(xi[3:])
    return a


def bracket(a, b):
    """Lie mötərizəsi (kommutator) [a, b] = vee(â·b̂ − b̂·â). Antisimmetrikdir: [a, b] = −[b, a]."""
    return ad(a) @ b


def _q_block(xi):
    """SE(3) sol Yakobianının sol-aşağı 3×3 bloku (Barfoot, ξ = (ω, v) qaydasına çevrilib)."""
    w, v = xi[:3], xi[3:]
    c1, c2, c3 = _coeffs_q(np.linalg.norm(w))
    W, V = hat3(w), hat3(v)
    WV, VW = W @ V, V @ W
    WVW = WV @ W
    return 0.5 * V + c1 * (WV + VW + WVW) + c2 * (W @ WV + VW @ W - 3.0 * WVW) + c3 * (WVW @ W + W @ WVW)


def jl_se3(xi):
    """SE(3) sol Yakobianı: [[Jl(ω), 0], [Q, Jl(ω)]]."""
    J = np.zeros((6, 6))
    Jw = jl_so3(xi[:3])
    J[:3, :3] = Jw
    J[3:, 3:] = Jw
    J[3:, :3] = _q_block(xi)
    return J


def jr_se3(xi):
    return jl_se3(-np.asarray(xi))


def jl_se3_inv(xi):
    """[[Jl⁻¹(ω), 0], [−Jl⁻¹(ω)·Q·Jl⁻¹(ω), Jl⁻¹(ω)]] — 6×6 tərsləmə olmadan."""
    J = np.zeros((6, 6))
    Ji = jl_so3_inv(xi[:3])
    J[:3, :3] = Ji
    J[3:, 3:] = Ji
    J[3:, :3] = -Ji @ _q_block(xi) @ Ji
    return J


def jr_se3_inv(xi):
    return jl_se3_inv(-np.asarray(xi))


def bch(a, b):
    """log(exp(a)·exp(b)) ≈ a + b + ½[a,b] + 1/12([a,[a,b]] − [b,[a,b]]) − 1/24[b,[a,[a,b]]].

    Xəta O(|ξ|⁵). Kommutatorların sırası vacibdir: bch(a, b) ≠ bch(b, a), çünki [a, b] = −[b, a].
    Böyük twist-lər üçün dəqiq nəticə log_se3(exp_se3(a) @ exp_se3(b))-dir.
    """
    ab = bracket(a, b)
    aab = bracket(a, ab)
    return a + b + 0.5 * ab + (aab - bracket(b, ab)) / 12.0 - bracket(b, aab) / 24.0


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
