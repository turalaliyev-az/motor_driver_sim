"""Səhnə: masadakı əşyalar və tutucu ilə qarşılıqlı təsir (sadə, kinematik "fizika").

Tutma şərti (barmaqlar alətin Z oxu boyunca bağlanır, alət X = yaxınlaşma istiqaməti):
  * əşya barmaqlar arasındadır: alət çərçivəsində |p_y| barmaq eni daxilində, şaquli üst-üstə düşmə ≥ 1 sm
  * barmaqların yarım açılışı əşyanın Z boyunca yarım enindən ≤ 1.5 mm böyükdür (təmas)
Tutulanda əşya Z boyunca mərkəzə çəkilir (paralel tutucu belə edir) və alətə bərkidilir.
Açılanda əşya masaya düşür: yalnız yaw saxlanılır, alt səthi z = 0-a oturur.
Barmaq açıq əşyaya dəyərsə və ya masaya girərsə toqquşma qeydə alınır.
"""
from dataclasses import dataclass, field

import numpy as np

from .lie import exp_so3, inv_se3, make_T, yaw_of

FINGER_T = 0.012      # barmaq qalınlığı (Z)
FINGER_W = 0.022      # barmaq eni (alət Y)
FINGER_X = (-0.045, 0.005)  # barmağın TCP-yə nəzərən alət X boyunca uzanması
CONTACT = 0.0015


@dataclass
class SceneObject:
    name: str
    shape: str              # "box" | "cylinder"
    size: np.ndarray        # box: (x, y, z) tam ölçü; cylinder: (diametr, diametr, hündürlük)
    T: np.ndarray           # dünya pozası (mərkəz)
    color: tuple = (0.8, 0.3, 0.2)
    attached: bool = False
    T_rel: np.ndarray = field(default=None)  # alət -> əşya, tutulanda

    def half_extent_along(self, axis_world):
        a = self.T[:3, :3].T @ axis_world
        if self.shape == "box":
            return float(np.sum(np.abs(a) * self.size / 2))
        r, h = self.size[0] / 2, self.size[2] / 2
        return float(r * np.hypot(a[0], a[1]) + h * abs(a[2]))

    def primitive(self):
        if self.shape == "box":
            return ("box", np.asarray(self.size, float))
        return ("cylinder", self.size[0] / 2, float(self.size[2]))

    def pose_xy_yaw(self):
        return float(self.T[0, 3]), float(self.T[1, 3]), yaw_of(self.T[:3, :3])


def make_object(name, shape, size, x, y, yaw, color):
    size = np.asarray(size, float)
    return SceneObject(name, shape, size, make_T(exp_so3([0, 0, yaw]), [x, y, size[2] / 2]), tuple(color))


class Scene:
    def __init__(self, objects):
        self.objects = list(objects)
        self.events = []  # (vaxt, mətn)
        self.n_collisions = 0
        self._colliding = set()

    def held(self):
        return next((o for o in self.objects if o.attached), None)

    def step(self, t, T_tool, g):
        """T_tool: alət (TCP) pozası, g: barmaq yarım açılışı (m)."""
        z_tool = T_tool[:3, 2]
        held = self.held()
        if held is not None:
            held.T = T_tool @ held.T_rel
            if g > held.half_extent_along(z_tool) + 0.004:
                self._release(t, held)
            return
        T_inv = inv_se3(T_tool)
        for o in self.objects:
            p = (T_inv @ o.T[:, 3])[:3]
            ex = o.half_extent_along(T_tool[:3, 0])
            ey = o.half_extent_along(T_tool[:3, 1])
            ez = o.half_extent_along(z_tool)
            v_overlap = min(FINGER_X[1], p[0] + ex) - max(FINGER_X[0], p[0] - ex)
            lateral = abs(p[1]) < ey + FINGER_W / 2
            if v_overlap > 0.01 and lateral and abs(p[2]) < ez and g <= ez + CONTACT and g >= ez - 0.006:
                # tutuldu: əşyanı barmaqların ortasına çək; qutunun üzü barmaqlara yapışır (fırlanır)
                o.T = o.T.copy()
                o.T[:3, 3] -= z_tool * p[2]
                turn = self._align_to_fingers(o, T_tool) if o.shape == "box" else 0.0
                o.T_rel = T_inv @ o.T
                o.attached = True
                self.events.append((t, f"{o.name} tutuldu (mərkəzə sürüşmə {-p[2] * 1e3:+.1f} mm, "
                                       f"barmaqlara düzlənmə {np.degrees(turn):+.1f}°)"))
                self._colliding.discard(o.name)
                return
            # toqquşma: barmaq əşyanın içinə girir
            fa = (g, g + FINGER_T)
            fb = (-g - FINGER_T, -g)
            oz = (p[2] - ez, p[2] + ez)
            hit = v_overlap > 0.002 and lateral and any(min(f[1], oz[1]) - max(f[0], oz[0]) > 0.002 for f in (fa, fb))
            if hit and o.name not in self._colliding:
                self._colliding.add(o.name)
                self.n_collisions += 1
                self.events.append((t, f"TOQQUŞMA: barmaq {o.name} ilə (açılış {g * 1e3:.1f} mm, lazım {ez * 1e3:.1f})"))
            elif not hit:
                self._colliding.discard(o.name)

    @staticmethod
    def _align_to_fingers(o, T_tool):
        """Qutunun barmaq oxuna (alət Z) ən yaxın üfüqi oxunu ona paralel et: alət X ətrafında fırlanma."""
        x, z = T_tool[:3, 0], T_tool[:3, 2]
        R = o.T[:3, :3]
        cand = [k for k in range(3) if abs(R[:, k] @ x) < 0.5]
        if not cand:
            return 0.0
        k = max(cand, key=lambda i: abs(R[:, i] @ z))
        a = R[:, k] * np.sign(R[:, k] @ z)
        a = a - (a @ x) * x
        a /= np.linalg.norm(a)
        ang = float(np.arctan2(np.cross(a, z) @ x, a @ z))
        o.T[:3, :3] = exp_so3(x * ang) @ R
        return ang

    def _release(self, t, o):
        x, y, yaw = o.pose_xy_yaw()
        bottom = o.T[2, 3] - o.half_extent_along(np.array([0, 0, 1.0]))
        o.attached = False
        o.T_rel = None
        o.T = make_T(exp_so3([0, 0, yaw]), [x, y, o.size[2] / 2])
        note = "" if abs(bottom) < 0.006 else f", {bottom * 1e3:.0f} mm hündürlükdən düşdü"
        self.events.append((t, f"{o.name} buraxıldı: ({x:.3f}, {y:.3f}) m, yaw {np.degrees(yaw):.1f}°{note}"))

    def primitives(self):
        return [(o.T, o.primitive()) for o in self.objects]
