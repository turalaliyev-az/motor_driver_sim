"""Trayektoriyalar: SE(3) geodezikləri (vint hərəkəti) və oynaq fəzasında hamar keçidlər.

  quintic(s)       5-ci dərəcə zaman miqyası: s(0)=0, s(1)=1, sürət və təcil uclarda 0
  cartesian_move   T(s) = T0 · exp(s · log(T0⁻¹ T1)) — alət sabit body-twist ilə hərəkət edir
                   (Lie qrupunda "düz xətt"); hər nümunədə IK əvvəlki həlldən başlayır
  joint_move       oynaq fəzasında quintic (böyük keçidlər üçün)

Müddət avtomatik seçilir: Kartezian sürət/bucaq sürəti və oynaq sürət limitləri
(quintic-in pik sürəti orta sürətin 1.875 qatıdır).
"""
from dataclasses import dataclass, field

import numpy as np

from .lie import interp_decoupled, interp_se3, inv_se3, log_se3

PEAK = 1.875  # quintic: max(ds/dt) = 1.875 / T


def quintic(s):
    s = np.clip(s, 0.0, 1.0)
    return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5


def quintic_d(s):
    s = np.clip(s, 0.0, 1.0)
    return 30 * s ** 2 - 60 * s ** 3 + 30 * s ** 4


@dataclass
class Segment:
    name: str
    t: np.ndarray            # s, 0-dan
    q: np.ndarray            # N × n
    qd: np.ndarray           # N × n
    tcp: np.ndarray = field(default=None)  # N × 3 (yoxlama və vizual üçün)

    @property
    def duration(self):
        return float(self.t[-1])


class MotionError(RuntimeError):
    pass


def _finish(name, t, q, chain):
    qd = np.gradient(q, t, axis=0)
    qd[0] = 0.0
    qd[-1] = 0.0
    tcp = np.array([chain.fk(x)[:3, 3] for x in q])
    return Segment(name, t, q, qd, tcp)


def joint_move(chain, q0, q1, name="joint", dt=0.02, vel_scale=0.35, t_min=0.6):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    dq = np.abs(q1 - q0)
    T = max(t_min, float(np.max(PEAK * dq / (chain.vmax * vel_scale))))
    n = max(2, int(np.ceil(T / dt)) + 1)
    t = np.linspace(0.0, T, n)
    s = quintic(t / T)
    q = q0 + np.outer(s, q1 - q0)
    return _finish(name, t, q, chain)


def cartesian_move(chain, q0, T1, name="cartesian", v_lin=0.12, w_ang=0.8, dt=0.02, vel_scale=0.35,
                   t_min=0.6, mode="screw", n_geo=60, max_joint_step=0.08):
    """q0-dan T1-ə Lie qrupu geodezikası boyunca. mode: 'screw' (SE(3)) və ya 'decoupled' (R³×SO(3))."""
    q0 = np.asarray(q0, float)
    T0 = chain.fk(q0)
    interp = interp_se3 if mode == "screw" else interp_decoupled
    xi = log_se3(inv_se3(T0) @ T1)
    ang = float(np.linalg.norm(xi[:3]))
    # TCP yolunun uzunluğu (vint hərəkətində əyri ola bilər): sıx nümunə ilə ölç
    ss = np.linspace(0.0, 1.0, n_geo + 1)
    poses = [interp(T0, T1, s) for s in ss]
    path_len = float(np.sum(np.linalg.norm(np.diff([P[:3, 3] for P in poses], axis=0), axis=1)))

    # yol boyu IK (həndəsi parametr s üzrə), əvvəlki həll növbəti üçün başlanğıc
    qs = [q0]
    q = q0
    for P in poses[1:]:
        q, ok, _ = chain.ik(P, q)
        if not ok:
            raise MotionError(f"{name}: yolun s={ss[len(qs)]:.2f} nöqtəsində IK həlli yoxdur")
        if np.max(np.abs(q - qs[-1])) > max_joint_step:
            raise MotionError(f"{name}: s={ss[len(qs)]:.2f}-də oynaq sıçrayışı "
                              f"{np.degrees(np.max(np.abs(q - qs[-1]))):.1f}° (sinqulyarlıq yaxınlığı?)")
        qs.append(q)
    qs = np.array(qs)

    # müddət: Kartezian limitlər + oynaq limitləri (dq/ds-in maksimumu)
    dq_ds = np.max(np.abs(np.diff(qs, axis=0)), axis=0) * n_geo
    T = max(t_min, PEAK * path_len / v_lin, PEAK * ang / w_ang,
            float(np.max(PEAK * dq_ds / (chain.vmax * vel_scale))))
    n = max(2, int(np.ceil(T / dt)) + 1)
    t = np.linspace(0.0, T, n)
    s_t = quintic(t / T)
    # geometrik nümunələr arasında oynaq dəyərlərini interpolyasiya et, sonra dəqiqləşdir
    q_t = np.array([np.interp(s_t, ss, qs[:, k]) for k in range(chain.n)]).T
    q_ref = []
    for s, qg in zip(s_t, q_t):
        qr, ok, _ = chain.ik(interp(T0, T1, s), qg, max_iter=20)
        q_ref.append(qr if ok else qg)
    return _finish(name, t, np.array(q_ref), chain)


def concat(segments):
    """Ardıcıl seqmentləri bir trayektoriyada birləşdirir."""
    ts, qs, qds = [], [], []
    t0 = 0.0
    for k, sgm in enumerate(segments):
        sl = slice(0 if k == 0 else 1, None)
        ts.append(sgm.t[sl] + t0)
        qs.append(sgm.q[sl])
        qds.append(sgm.qd[sl])
        t0 += sgm.duration
    return np.concatenate(ts), np.concatenate(qs), np.concatenate(qds)
