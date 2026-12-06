#!/usr/bin/env python3
"""URDF-dən firmware üçün robot modeli və C testləri üçün istinad dəyərləri yaradır.

  firmware/kin/arm_model.{h,c}  vint oxları S, alətin q = 0 pozası M, oynaq limitləri (base_link -> tool0)
  sim/kin_ref.h                 double dəqiqlikli nəticələr (Python lie.py / kinematics.py):
                                sim/test_kin.c float32 C kodunu bunlarla müqayisə edir

ROS mühiti lazımdır (xacro və robot_arm_description):
  source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
  python3 tools/gen_kin_ref.py          (və ya: make kin-ref)
"""
import os
import subprocess
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "ros2_ws", "src", "robot_arm_manipulation"))

from robot_arm_manipulation.kinematics import PoeChain, UrdfModel  # noqa: E402
from robot_arm_manipulation.lie import exp_se3, jl_se3, jl_se3_inv, log_se3  # noqa: E402

HEADER = "/* AVTOMATİK YARADILIB: tools/gen_kin_ref.py — əl ilə dəyişməyin. */\n"


def load_chain():
    from ament_index_python.packages import get_package_share_directory
    share = get_package_share_directory("robot_arm_description")
    xml = subprocess.run(["xacro", f"{share}/urdf/robot_arm.urdf.xacro"], check=True, capture_output=True,
                         text=True).stdout
    return PoeChain(UrdfModel(xml), "base_link", "tool0")


def f32(x):
    """float literal: 9 rəqəm float32-ni dəqiq bərpa edir. URDF rpy-dən gələn ~1e-16 səs-küyü 0 olur."""
    x = float(x)
    if abs(x) < 1e-12:
        x = 0.0
    s = f"{x:.9g}"
    if "e" not in s and "." not in s and "inf" not in s:
        s += ".0"
    return s + "f"


def f64(x):
    return repr(float(x))


def arr(vals, fmt):
    return "{" + ", ".join(fmt(v) for v in vals) + "}"


def mat(M, fmt):
    return "{" + ", ".join(arr(row, fmt) for row in np.asarray(M)) + "}"


def write_model(chain):
    names = ", ".join(chain.names)
    h = HEADER + f"""/* Robot qolu: base_link -> tool0 ({names}). Mənbə: robot_arm_description URDF. */
#ifndef ARM_MODEL_H
#define ARM_MODEL_H

#include "kin.h"

#define ARM_N_JOINTS {chain.n}u

extern const kin_chain_t kin_arm_model;

#endif /* ARM_MODEL_H */
"""
    S = ",\n        ".join(arr(s, f32) for s in chain.S)
    M = chain.M
    c = HEADER + f"""#include "arm_model.h"

/* S: fəza vint oxları (ω, v), q = 0-da. M: alətin q = 0 pozası. */
const kin_chain_t kin_arm_model = {{
    .n = ARM_N_JOINTS,
    .S = {{
        {S},
    }},
    .M = {{.R = {{.m = {mat(M[:3, :3], f32)}}}, .p = {arr(M[:3, 3], f32)}}},
    .q_min  = {arr(chain.lower, f32)},
    .q_max  = {arr(chain.upper, f32)},
    .qd_max = {arr(chain.vmax, f32)},
}};
"""
    for path, text in (("firmware/kin/arm_model.h", h), ("firmware/kin/arm_model.c", c)):
        with open(os.path.join(ROOT, path), "w") as f:
            f.write(text)


def write_ref(chain):
    rng = np.random.default_rng(2026)

    # θ: sıfıra yaxın, float Teylor sərhədi (1.0) ətrafında, π-yə yaxın; v ~ 0.5 m
    twists = []
    for th in (1e-7, 1e-3, 0.3, 0.99, 1.0, 1.01, 2.0, 3.0, np.pi - 1e-3):
        for _ in range(2):
            w = rng.normal(size=3)
            twists.append(np.concatenate([w * th / np.linalg.norm(w), 0.3 * rng.normal(size=3)]))
    tw = []
    for xi in twists:
        T = exp_se3(xi)
        tw.append(f"    {{{arr(xi, f64)},\n     {mat(T[:3, :3], f64)}, {arr(T[:3, 3], f64)},\n"
                  f"     {mat(jl_se3(xi), f64)},\n     {mat(jl_se3_inv(xi), f64)}}}")

    # kiçik twist-lər (məs. iki ardıcıl idarə dövrü arasında): BCH üçün
    bch = []
    for eps in (0.02, 0.05, 0.1):
        for _ in range(4):
            a, b = eps * rng.normal(size=(2, 6))
            z = log_se3(exp_se3(a) @ exp_se3(b))
            bch.append(f"    {{{arr(a, f64)}, {arr(b, f64)}, {arr(z, f64)}}}")

    fk = []
    lo, hi = np.maximum(chain.lower, -np.pi), np.minimum(chain.upper, np.pi)
    for _ in range(16):
        q = rng.uniform(lo, hi)
        T, Jb = chain.fk_and_jacobian_body(q)
        fk.append(f"    {{{arr(q, f64)},\n     {mat(T[:3, :3], f64)}, {arr(T[:3, 3], f64)},\n"
                  f"     {mat(Jb, f64)}}}")

    text = HEADER + f"""/* Python (double) istinad nəticələri: sim/test_kin.c üçün. */
#ifndef KIN_REF_H
#define KIN_REF_H

typedef struct {{
    double xi[6];
    double R[3][3], p[3]; /* exp(ξ)  */
    double jl[6][6];      /* Jl(ξ)   */
    double jl_inv[6][6];  /* Jl⁻¹(ξ) */
}} ref_twist_t;

typedef struct {{
    double a[6], b[6];
    double z[6]; /* log(exp(a)·exp(b)), dəqiq */
}} ref_bch_t;

typedef struct {{
    double q[{chain.n}];
    double R[3][3], p[3]; /* FK      */
    double jb[6][{chain.n}];       /* gövdə Yakobianı */
}} ref_fk_t;

static const ref_twist_t REF_TWIST[] = {{
{(','+chr(10)).join(tw)}
}};

static const ref_bch_t REF_BCH[] = {{
{(','+chr(10)).join(bch)}
}};

static const ref_fk_t REF_FK[] = {{
{(','+chr(10)).join(fk)}
}};

#define REF_N_TWIST ((int)(sizeof REF_TWIST / sizeof REF_TWIST[0]))
#define REF_N_BCH   ((int)(sizeof REF_BCH / sizeof REF_BCH[0]))
#define REF_N_FK    ((int)(sizeof REF_FK / sizeof REF_FK[0]))

#endif /* KIN_REF_H */
"""
    with open(os.path.join(ROOT, "sim/kin_ref.h"), "w") as f:
        f.write(text)


def main():
    chain = load_chain()
    write_model(chain)
    write_ref(chain)
    print(f"{chain.n} oynaq: firmware/kin/arm_model.{{h,c}}, sim/kin_ref.h yazıldı")


if __name__ == "__main__":
    main()
