"""Lie qrupu kinematikasının yoxlanışı (pytest).

URDF xacro ilə yaradılır (robot_arm_description quraşdırılmış olmalıdır: source install/setup.bash).
"""
import shutil
import subprocess

import numpy as np
import pytest

from robot_arm_manipulation.kinematics import PoeChain, UrdfModel
from math import factorial

from robot_arm_manipulation.lie import (ad, adjoint, bch, bracket, exp_se3, exp_so3, hat6, interp_se3, inv_se3,
                                        jl_se3, jl_se3_inv, jr_se3, jr_se3_inv, log_se3, log_so3, make_T)
from robot_arm_manipulation import motion

RNG = np.random.default_rng(7)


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


def rand_q(chain, rng=RNG):
    lo = np.maximum(chain.lower, -np.pi)
    hi = np.minimum(chain.upper, np.pi)
    return rng.uniform(lo, hi)


# ---------- Lie qrupu ----------
def test_exp_log_so3_roundtrip():
    for _ in range(200):
        w = RNG.normal(size=3)
        w *= RNG.uniform(0, np.pi - 1e-3) / np.linalg.norm(w)
        assert np.allclose(log_so3(exp_so3(w)), w, atol=1e-9)
    # π-yə çox yaxın və kiçik bucaqlar
    for th in (np.pi - 1e-7, 1e-9, 1e-5):
        w = np.array([0.3, -0.5, 0.8]); w *= th / np.linalg.norm(w)
        R = exp_so3(w)
        assert np.allclose(exp_so3(log_so3(R)), R, atol=1e-9)


def test_exp_log_se3_roundtrip():
    for _ in range(200):
        xi = RNG.normal(size=6)
        xi[:3] *= RNG.uniform(0, 3.0) / np.linalg.norm(xi[:3])
        T = exp_se3(xi)
        assert np.allclose(exp_se3(log_se3(T)), T, atol=1e-9)
        assert np.allclose(T[:3, :3].T @ T[:3, :3], np.eye(3), atol=1e-12)


def test_adjoint_identity():
    # T exp([ξ]) T⁻¹ = exp([Ad_T ξ])
    for _ in range(50):
        T = exp_se3(RNG.normal(size=6))
        xi = RNG.normal(size=6) * 0.5
        assert np.allclose(T @ exp_se3(xi) @ inv_se3(T), exp_se3(adjoint(T) @ xi), atol=1e-9)
        assert np.allclose(T @ hat6(xi) @ inv_se3(T), hat6(adjoint(T) @ xi), atol=1e-12)


def test_geodesic_endpoints_and_constant_twist():
    T0 = exp_se3(RNG.normal(size=6))
    T1 = exp_se3(RNG.normal(size=6))
    assert np.allclose(interp_se3(T0, T1, 0.0), T0, atol=1e-12)
    assert np.allclose(interp_se3(T0, T1, 1.0), T1, atol=1e-9)
    # bərabər addımlar: T(s)⁻¹T(s+h) hər yerdə eyni (sabit body twist)
    steps = [log_se3(inv_se3(interp_se3(T0, T1, s)) @ interp_se3(T0, T1, s + 0.1)) for s in (0.0, 0.3, 0.8)]
    assert np.allclose(steps[0], steps[1], atol=1e-9) and np.allclose(steps[0], steps[2], atol=1e-9)


# ---------- kommutator və Yakobianlar ----------
# θ: sıfıra yaxın, Teylor sərhədi (0.25) ətrafında, π-yə yaxın
THETAS = (1e-9, 1e-5, 1e-3, 0.1, 0.25 - 1e-9, 0.25, 0.25 + 1e-9, 0.7, 1.5, 2.5, np.pi - 1e-3)


def rand_twists(n_per_theta=8):
    rng = np.random.default_rng(3)
    for th in THETAS:
        for _ in range(n_per_theta):
            w = rng.normal(size=3)
            yield np.concatenate([w * th / np.linalg.norm(w), rng.normal(size=3)])


def ad_series(xi, offset):
    """Σ adⁿ/(n+offset)!: offset 0 -> exp(ad) = Ad(exp), offset 1 -> Jl."""
    S, P = np.zeros((6, 6)), np.eye(6)
    for n in range(60):
        S += P / float(factorial(n + offset))
        P = P @ ad(xi)
    return S


def test_bracket_is_matrix_commutator_and_lie_algebra():
    for _ in range(50):
        a, b, c = RNG.normal(size=(3, 6))
        A, B = hat6(a), hat6(b)
        assert np.allclose(hat6(bracket(a, b)), A @ B - B @ A, atol=1e-12)
        assert np.allclose(bracket(a, b), -bracket(b, a), atol=1e-12)
        jacobi = bracket(a, bracket(b, c)) + bracket(b, bracket(c, a)) + bracket(c, bracket(a, b))
        assert np.allclose(jacobi, 0.0, atol=1e-12)
        assert np.allclose(bracket(a, a), 0.0, atol=1e-15)


def test_adjoint_is_exp_of_ad():
    for xi in rand_twists(3):
        assert np.allclose(adjoint(exp_se3(xi)), ad_series(xi, 0), atol=1e-12)


def test_left_jacobian_series_and_identities():
    for xi in rand_twists():
        Jl, Jr = jl_se3(xi), jr_se3(xi)
        assert np.allclose(Jl, ad_series(xi, 1), atol=1e-12)
        assert np.allclose(Jl @ jl_se3_inv(xi), np.eye(6), atol=1e-12)
        assert np.allclose(Jr @ jr_se3_inv(xi), np.eye(6), atol=1e-12)
        assert np.allclose(Jl, adjoint(exp_se3(xi)) @ Jr, atol=1e-12)
        # ad(ξ)ξ = [ξ, ξ] = 0  =>  Jl(ξ)ξ = ξ
        assert np.allclose(Jl @ xi, xi, atol=1e-12)


def test_jacobians_finite_difference():
    """log(exp(δ)exp(ξ)) ≈ ξ + Jl⁻¹δ,  log(exp(ξ)exp(δ)) ≈ ξ + Jr⁻¹δ,  exp(ξ+δ) ≈ exp(Jlδ)exp(ξ)."""
    h = 1e-6
    for xi in rand_twists(2):
        Ti, Jli, Jri, Jl = exp_se3(xi), jl_se3_inv(xi), jr_se3_inv(xi), jl_se3(xi)
        for i in range(6):
            d = np.zeros(6)
            d[i] = h
            fd = (log_se3(exp_se3(d) @ Ti) - log_se3(exp_se3(-d) @ Ti)) / (2 * h)
            assert np.allclose(fd, Jli[:, i], atol=1e-8)
            fd = (log_se3(Ti @ exp_se3(d)) - log_se3(Ti @ exp_se3(-d))) / (2 * h)
            assert np.allclose(fd, Jri[:, i], atol=1e-8)
            fd = vee_se3((exp_se3(xi + d) - exp_se3(xi - d)) @ inv_se3(Ti) / (2 * h))
            assert np.allclose(fd, Jl[:, i], atol=1e-8)


def vee_se3(X):
    return np.array([X[2, 1], X[0, 2], X[1, 0], X[0, 3], X[1, 3], X[2, 3]])


def test_bch_order_of_commutators():
    """4-cü tərtib BCH: xəta ε⁵ kimi azalır. Sıranı dəyişmək (bch(b, a)) ε² xətası verir."""
    rng = np.random.default_rng(5)
    a0, b0 = rng.normal(size=(2, 6))
    errs = []
    for eps in (0.08, 0.04, 0.02):
        a, b = eps * a0, eps * b0
        z = log_se3(exp_se3(a) @ exp_se3(b))
        errs.append(np.linalg.norm(bch(a, b) - z))
        wrong = np.linalg.norm(bch(b, a) - z)
        assert wrong > 1e3 * errs[-1]
        assert np.allclose(wrong, np.linalg.norm(bracket(a, b)), rtol=0.05)  # fərq ≈ [a, b]
    assert errs[0] / errs[1] > 20 and errs[1] / errs[2] > 20  # ~2⁵ = 32


# ---------- robot ----------
def test_poe_matches_urdf_chain(model, chain):
    assert chain.names == [f"joint_{i}" for i in range(1, 7)]
    for _ in range(300):
        q = rand_q(chain)
        T_urdf = model.link_poses(dict(zip(chain.names, q)))["tool0"]
        assert np.allclose(chain.fk(q), T_urdf, atol=1e-12)


def test_home_pose(chain):
    T = chain.fk(np.zeros(6))
    # hamısı 0: TCP (l3 + lw, 0, hs + l2 - lt1 - lt2), alət X aşağı
    assert np.allclose(T[:3, 3], [0.46, 0.0, 0.57], atol=1e-12)
    assert np.allclose(T[:3, 0], [0, 0, -1], atol=1e-12)


def test_space_jacobian_finite_difference(chain):
    h = 1e-6
    for _ in range(50):
        q = rand_q(chain)
        Js = chain.jacobian_space(q)
        T = chain.fk(q)
        for i in range(6):
            dq = np.zeros(6); dq[i] = h
            # fəza twist-i: (Ṫ T⁻¹)^∨
            xi = log_se3(chain.fk(q + dq) @ inv_se3(T)) / h
            assert np.allclose(Js[:, i], xi, atol=1e-5)


def test_body_jacobian_finite_difference(chain):
    h = 1e-6
    for _ in range(50):
        q = rand_q(chain)
        T, Jb = chain.fk_and_jacobian_body(q)
        for i in range(6):
            dq = np.zeros(6); dq[i] = h
            xi = log_se3(inv_se3(T) @ chain.fk(q + dq)) / h
            assert np.allclose(Jb[:, i], xi, atol=1e-5)


def test_ik_random_reachable(chain):
    """Tək başlanğıc nöqtəsindən (həqiqi həll + 0.3 rad küy) Nyuton IK: ≥ 96% yığılır, kvadratik sürətlə."""
    rng = np.random.default_rng(11)
    n_ok, iters = 0, []
    for _ in range(400):
        q_true = rand_q(chain, rng)
        T_goal = chain.fk(q_true)
        q0 = np.clip(q_true + rng.normal(scale=0.3, size=6), chain.lower, chain.upper)
        q, ok, it = chain.ik(T_goal, q0)
        if ok:
            n_ok += 1
            iters.append(it)
            Tq = chain.fk(q)
            assert np.linalg.norm(Tq[:3, 3] - T_goal[:3, 3]) < 1e-5
            assert np.linalg.norm(log_so3(Tq[:3, :3].T @ T_goal[:3, :3])) < 1e-5
    assert n_ok >= 384, n_ok
    assert np.median(iters) <= 6


def test_top_down_grasp_workspace(chain):
    # masadakı iş sahəsi: alət X aşağı, istənilən yaw; pick_place-dəki kimi bir neçə başlanğıc
    def seeds(x, y):
        out = []
        for b in (np.radians([0, -55, -34, -89, 0, 0]), np.radians([0, -55, -30, 95, 180, 0])):
            b[0] = np.arctan2(y, x)
            out += [b, b + np.radians([0, 0, 0, 0, 0, 90]), b - np.radians([0, 0, 0, 0, 0, 90])]
        return out
    for x in np.linspace(0.28, 0.62, 5):
        for y in np.linspace(-0.32, 0.32, 5):
            for yaw in (0.0, 1.2, -0.7):
                z_axis = np.array([np.cos(yaw), np.sin(yaw), 0.0])
                x_axis = np.array([0.0, 0.0, -1.0])
                R = np.column_stack([x_axis, np.cross(z_axis, x_axis), z_axis])
                T = make_T(R, np.array([x, y, 0.03]))
                q, ok = chain.ik_multi(T, seeds(x, y))
                assert ok, (x, y, yaw)


def test_cartesian_move_is_straight(chain):
    q0, ok = chain.ik_multi(make_T(np.column_stack([[0, 0, -1], [0, 1, 0], [1, 0, 0]]), [0.45, 0.1, 0.15]),
                            [np.zeros(6)])
    assert ok
    T0 = chain.fk(q0)
    T1 = T0.copy(); T1[2, 3] = 0.04
    seg = motion.cartesian_move(chain, q0, T1, name="eniş")
    # saf translyasiya: TCP düz xətt üzrə
    d = seg.tcp - seg.tcp[0]
    assert np.max(np.abs(d[:, :2])) < 1e-4
    assert abs(seg.tcp[-1, 2] - 0.04) < 1e-5
    assert np.all(np.abs(seg.qd) <= chain.vmax * 0.36)
