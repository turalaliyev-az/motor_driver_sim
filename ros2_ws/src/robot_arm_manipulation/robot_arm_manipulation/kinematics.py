"""Robot kinematikası Lie qrupları ilə: eksponensiallar hasili (Product of Exponentials).

URDF-dən oxlar avtomatik çıxarılır. Hər oynaq q = 0 vəziyyətində dünya çərçivəsində
bir vint oxu (screw axis) Sᵢ = (ωᵢ, vᵢ) ∈ se(3) verir:
    fırlanan oynaq:  ωᵢ = oxun istiqaməti,  vᵢ = −ωᵢ × pᵢ   (pᵢ — ox üzərində nöqtə)
    xətti oynaq:     ωᵢ = 0,                vᵢ = istiqamət

    T(q) = exp([S₁]q₁) · exp([S₂]q₂) ⋯ exp([Sₙ]qₙ) · M          (M = T(0))

Fəza Yakobianı (space Jacobian), sütun i:
    Jsᵢ = Ad( exp([S₁]q₁)⋯exp([Sᵢ₋₁]qᵢ₋₁) ) · Sᵢ
Gövdə Yakobianı:  Jb = Ad(T⁻¹) · Js

Tərs kinematika: Nyuton-Rafson SE(3) üzərində. Xəta twist-i
    Vb = log( T(q)⁻¹ · T_hədəf ) ∈ se(3)    (alət çərçivəsində)
    Δq = Jbᵀ (Jb Jbᵀ + λ²I)⁻¹ Vb           (sönümlü ən kiçik kvadratlar)
Bu, Eyler bucaqları və ya kvaternion fərqi yox, qrupun öz həndəsəsidir: xəta qrupdakı ən qısa
"burulma"dır və hədəfə yaxınlaşdıqca kvadratik yığılır.
"""
import xml.etree.ElementTree as ET

import numpy as np

from .lie import adjoint, exp_se3, inv_se3, log_se3, make_T, rpy_to_rot


class UrdfJoint:
    def __init__(self, el):
        self.name = el.get("name")
        self.type = el.get("type")
        self.parent = el.find("parent").get("link")
        self.child = el.find("child").get("link")
        o = el.find("origin")
        xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
        rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
        self.origin = make_T(rpy_to_rot(*rpy), np.array(xyz))
        a = el.find("axis")
        ax = np.array([float(v) for v in a.get("xyz").split()]) if a is not None else np.array([1.0, 0, 0])
        self.axis = ax / np.linalg.norm(ax)
        lim = el.find("limit")
        self.lower = float(lim.get("lower", "-inf")) if lim is not None else -np.inf
        self.upper = float(lim.get("upper", "inf")) if lim is not None else np.inf
        self.velocity = float(lim.get("velocity", "inf")) if lim is not None else np.inf
        if self.type == "continuous":
            self.lower, self.upper = -np.inf, np.inf
        m = el.find("mimic")
        self.mimic = None
        if m is not None:
            self.mimic = (m.get("joint"), float(m.get("multiplier", "1")), float(m.get("offset", "0")))

    @property
    def movable(self):
        return self.type in ("revolute", "continuous", "prismatic")

    def motion(self, q):
        """Oynağın öz çərçivəsində hərəkəti: origin · exp([a]q)."""
        if self.type in ("revolute", "continuous"):
            return self.origin @ exp_se3(np.concatenate([self.axis * q, np.zeros(3)]))
        if self.type == "prismatic":
            return self.origin @ make_T(p=self.axis * q)
        return self.origin


class UrdfModel:
    """URDF ağacı: istənilən link-in dünya pozası (klassik zəncir FK) və vizual həndəsələr."""

    def __init__(self, xml_text):
        root = ET.fromstring(xml_text)
        self.joints = {}
        self.child_joint = {}  # link -> onu valideyninə bağlayan oynaq
        for el in root.findall("joint"):
            j = UrdfJoint(el)
            self.joints[j.name] = j
            self.child_joint[j.child] = j
        self.links = {el.get("name"): el for el in root.findall("link")}
        parents = {j.parent for j in self.joints.values()}
        children = {j.child for j in self.joints.values()}
        roots = [n for n in self.links if n not in children]
        self.root = roots[0] if roots else next(iter(parents))

    def chain(self, base, tip):
        """base -> tip yolundakı oynaqlar (sırayla)."""
        out, link = [], tip
        while link != base:
            j = self.child_joint.get(link)
            if j is None:
                raise ValueError(f"{tip} linki {base}-dən törəmir")
            out.append(j)
            link = j.parent
        return out[::-1]

    def joint_value(self, j, q):
        if j.mimic is not None:
            name, mul, off = j.mimic
            return mul * q.get(name, 0.0) + off
        return q.get(j.name, 0.0)

    def link_poses(self, q):
        """{link: 4×4 dünya pozası}; q: {oynaq adı: dəyər}. Mimic oynaqları nəzərə alınır."""
        poses = {self.root: np.eye(4)}
        pending = list(self.joints.values())
        while pending:
            rest = []
            for j in pending:
                if j.parent in poses:
                    poses[j.child] = poses[j.parent] @ j.motion(self.joint_value(j, q))
                else:
                    rest.append(j)
            if len(rest) == len(pending):
                break
            pending = rest
        return poses

    def visuals(self, skip_prefix=("camera",)):
        """[(link, local_T, ('box', size) | ('cylinder', r, l) | ('sphere', r))]"""
        return self._primitives("visual", skip_prefix)

    def collisions(self, skip_prefix=("camera",)):
        """Toqquşma həndəsələri: visuals ilə eyni format, <collision> elementlərindən."""
        return self._primitives("collision", skip_prefix)

    def _primitives(self, tag, skip_prefix):
        out = []
        for name, el in self.links.items():
            if name.startswith(skip_prefix):
                continue
            for v in el.findall(tag):
                o = v.find("origin")
                xyz = [float(x) for x in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
                rpy = [float(x) for x in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
                T = make_T(rpy_to_rot(*rpy), np.array(xyz))
                g = v.find("geometry")
                if g is None:
                    continue
                if g.find("box") is not None:
                    shape = ("box", np.array([float(x) for x in g.find("box").get("size").split()]))
                elif g.find("cylinder") is not None:
                    c = g.find("cylinder")
                    shape = ("cylinder", float(c.get("radius")), float(c.get("length")))
                elif g.find("sphere") is not None:
                    shape = ("sphere", float(g.find("sphere").get("radius")))
                else:
                    continue
                out.append((name, T, shape))
        return out


ARM_LINKS = ("world", "base_link", "tool0", "camera_depth_optical_frame")


def missing_links(model, required=ARM_LINKS):
    """Bu robot qolunun URDF-idirmi? Eyni ROS domain-də başqa robot (məs. rover) öz /robot_description-unu
    nəşr edə bilər — onu qəbul etməmək üçün."""
    return [n for n in required if n not in model.links]


class PoeChain:
    """base -> tip zənciri eksponensiallar hasili şəklində."""

    def __init__(self, model: UrdfModel, base="base_link", tip="tool0"):
        self.model = model
        self.base, self.tip = base, tip
        chain = model.chain(base, tip)
        self.joints = [j for j in chain if j.movable and j.mimic is None]
        self.names = [j.name for j in self.joints]
        self.lower = np.array([j.lower for j in self.joints])
        self.upper = np.array([j.upper for j in self.joints])
        self.vmax = np.array([j.velocity for j in self.joints])
        # q = 0-da hər oynaq çərçivəsinin pozası -> vint oxu
        T = np.eye(4)
        S = []
        for j in chain:
            T = T @ j.origin  # oynaq çərçivəsi (hərəkətdən əvvəl), q = 0
            if j.movable and j.mimic is None:
                w = T[:3, :3] @ j.axis
                if j.type == "prismatic":
                    S.append(np.concatenate([np.zeros(3), w]))
                else:
                    p = T[:3, 3]
                    S.append(np.concatenate([w, -np.cross(w, p)]))
        self.S = np.array(S)  # n × 6
        self.M = T             # tip-in q = 0 pozası
        self.n = len(self.joints)

    # ---- irəli kinematika ----
    def fk(self, q):
        T = np.eye(4)
        for Si, qi in zip(self.S, q):
            T = T @ exp_se3(Si * qi)
        return T @ self.M

    def fk_and_jacobian_space(self, q):
        """Bir keçiddə: T(q) və Js(q)."""
        J = np.zeros((6, self.n))
        T = np.eye(4)
        for i, (Si, qi) in enumerate(zip(self.S, q)):
            J[:, i] = adjoint(T) @ Si
            T = T @ exp_se3(Si * qi)
        return T @ self.M, J

    def jacobian_space(self, q):
        return self.fk_and_jacobian_space(q)[1]

    def fk_and_jacobian_body(self, q):
        T, Js = self.fk_and_jacobian_space(q)
        return T, adjoint(inv_se3(T)) @ Js

    def manipulability(self, q):
        _, Jb = self.fk_and_jacobian_body(q)
        return float(np.sqrt(max(np.linalg.det(Jb @ Jb.T), 0.0)))

    # ---- tərs kinematika ----
    def ik(self, T_goal, q0, tol_p=1e-5, tol_r=1e-5, max_iter=100, lam=1e-3, step_max=0.5):
        """Nyuton-Rafson SE(3)-də. Qaytarır: (q, ok, iterasiya sayı).

        Addım: Δq = Jbᵀ(Jb Jbᵀ + λ²W)⁻¹ Vb,  Vb = log(T⁻¹ T_hədəf).
        Oynaq limitləri hər addımdan sonra kəsilir; addım step_max rad ilə məhdudlaşdırılır.
        """
        q = np.clip(np.asarray(q0, float).copy(), self.lower, self.upper)
        best = np.inf
        stall = 0
        for it in range(max_iter):
            T, Jb = self.fk_and_jacobian_body(q)
            Vb = log_se3(inv_se3(T) @ T_goal)
            e_r = np.linalg.norm(Vb[:3])
            e_p = np.linalg.norm(T[:3, 3] - T_goal[:3, 3])
            if e_r < tol_r and e_p < tol_p:
                return q, True, it
            # limitə dirənib irəliləmirsə dayan (başqa başlanğıc nöqtəsi lazımdır)
            e = e_p + 0.1 * e_r
            if e < 0.95 * best:
                best, stall = e, 0
            else:
                stall += 1
                if stall > 20:
                    break
            A = Jb @ Jb.T + (lam ** 2) * np.eye(6)
            dq = Jb.T @ np.linalg.solve(A, Vb)
            m = np.max(np.abs(dq))
            if m > step_max:
                dq *= step_max / m
            q = np.clip(q + dq, self.lower, self.upper)
        T = self.fk(q)
        ok = np.linalg.norm(log_se3(inv_se3(T) @ T_goal)[:3]) < 1e-4 and np.linalg.norm(T[:3, 3] - T_goal[:3, 3]) < 1e-4
        return q, bool(ok), it + 1

    def ik_multi(self, T_goal, seeds, **kw):
        """Bir neçə başlanğıc nöqtədən; ilk seed-ə ən yaxın uğurlu həlli qaytarır."""
        best = None
        ref = np.asarray(seeds[0], float)
        for s in seeds:
            q, ok, _ = self.ik(T_goal, s, **kw)
            if ok:
                d = float(np.max(np.abs(q - ref)))
                if best is None or d < best[1]:
                    best = (q, d)
        return (best[0], True) if best else (None, False)


def screw_table(chain: PoeChain):
    """İnsan üçün: oynaq, ω, v, q = ω × v / |ω|² (ox üzərində ən yaxın nöqtə)."""
    rows = []
    for name, S in zip(chain.names, chain.S):
        w, v = S[:3], S[3:]
        if np.linalg.norm(w) > 1e-9:
            p = np.cross(w, v) / np.dot(w, w)
            rows.append((name, w, v, p))
        else:
            rows.append((name, w, v, None))
    return rows
