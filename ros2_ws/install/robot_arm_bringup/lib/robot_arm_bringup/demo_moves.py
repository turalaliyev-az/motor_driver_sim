#!/usr/bin/env python3
"""Brauzer görüntüləyicisindəki hərəkətləri ROS 2 üzərindən göndərir və izləmə xətasını ölçür.

    ros2 run robot_arm_bringup demo_moves.py            # bir dəfə
    ros2 run robot_arm_bringup demo_moves.py --loop     # dayanmadan təkrar (RViz-də baxmaq üçün)

Yol: ros2_control JointTrajectoryController -> CanArmSystem -> CAN STREAM (500 Hz) -> node-lar.
Ölçmə: arm_controller/controller_state (reference və feedback). Feedback node-ların STATUS-da
bildirdiyi mövqedir (0.01° addım); J5 açıq döngüdür və valın deyil, motorun mövqeyini bildirir.
"""
import argparse
import math
import sys
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = [f"joint_{i}" for i in range(1, 7)]
HOME = [0.0] * 6
WAYPOINTS = [  # dərəcə; sim/bus_sim.c ilə eyni
    [60.0, -45.0, 90.0, 30.0, 180.0, 400.0],
    [-30.0, 20.0, 0.0, 29.5, -90.0, 250.0],
    [40.0, -60.0, 80.0, 0.0, 90.0, 600.0],
]
SEG = 1.2      # s, hər hərəkət (sürət limitləri daxilində)
HOLD = 0.6     # s, hər nöqtədə dayanma
T_HOME = 3.0   # s, başlanğıca qayıtma
DT = 0.02      # s, trayektoriya nöqtələri arası


def min_jerk(s):
    return s ** 3 * (10 - 15 * s + 6 * s * s), 30 * s * s * (1 - s) ** 2


def build(start_deg):
    """[(t, q_deg[6], v_deg_s[6])], ölçmə pəncərələri [(t0, t1, hədəf_deg)]."""
    plan = [(start_deg, HOME, T_HOME, 0.3)] if np.max(np.abs(np.subtract(start_deg, HOME))) > 0.05 else []
    prev = HOME
    for w in WAYPOINTS:
        plan.append((prev, w, SEG, HOLD))
        prev = w
    plan.append((prev, HOME, T_HOME, 0.5))
    pts, holds, t0 = [], [], 0.0
    for a, b, dur, hold in plan:
        a, b = np.array(a, float), np.array(b, float)
        n = int(round(dur / DT))
        for k in range(1, n + 1):
            s = k / n
            p, dp = min_jerk(s)
            pts.append((t0 + k * DT, a + (b - a) * p, (b - a) * dp / dur))
        t0 += dur
        pts.append((t0 + hold, b, np.zeros(6)))
        holds.append((t0 + hold - 0.3, t0 + hold, b))
        t0 += hold
    return pts, holds


class Demo(Node):
    def __init__(self):
        super().__init__("demo_moves")
        self.client = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.samples = []  # (t, ref[6], fb[6]) dərəcə
        self.recording = False
        self.last_fb = None
        self.create_subscription(JointTrajectoryControllerState, "/arm_controller/controller_state", self.on_state, 50)

    def on_state(self, m):
        idx = [m.joint_names.index(j) for j in JOINTS]
        fb = np.degrees([m.feedback.positions[i] for i in idx])
        self.last_fb = fb
        if self.recording and len(m.reference.positions) == 6:
            ref = np.degrees([m.reference.positions[i] for i in idx])
            self.samples.append((time.monotonic(), ref, fb))

    def run_once(self):
        while self.last_fb is None and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
        pts, holds = build(list(self.last_fb))
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        for t, q, v in pts:
            p = JointTrajectoryPoint()
            p.positions = [math.radians(x) for x in q]
            p.velocities = [math.radians(x) for x in v]
            p.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            goal.trajectory.points.append(p)
        self.get_logger().info(f"{len(pts)} nöqtə, {pts[-1][0]:.1f} s göndərilir")
        self.samples.clear()
        self.recording = True
        t_start = time.monotonic()
        fut = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut)
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.get_logger().error("Hədəf qəbul edilmədi")
            return False
        res = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res)
        self.recording = False
        code = res.result().result.error_code
        if code != 0:
            self.get_logger().error(f"Trayektoriya xəta ilə bitdi: error_code={code} {res.result().result.error_string}")
        self.report(t_start, holds)
        return code == 0

    def report(self, t_start, holds):
        if len(self.samples) < 50:
            print("Kifayət qədər ölçmə yoxdur")
            return
        t = np.array([s[0] - t_start for s in self.samples])
        ref = np.array([s[1] for s in self.samples])
        fb = np.array([s[2] for s in self.samples])
        print(f"\n{'':4}{'dayanma (maks)':>16}{'gecikmə':>10}{'hərəkət rms':>13}{'hərəkət maks':>14}")
        for j in range(6):
            hold_err = 0.0
            for a, b, target in holds:
                m = (t >= a) & (t < b)
                if m.any():
                    hold_err = max(hold_err, float(np.max(np.abs(fb[m, j] - target[j]))))
            # sabit gecikməni (interpolyasiya + STATUS yolu) ən yaxşı uyğunluqla çıxar
            best = (1e9, 0.0, 0.0)
            for d in np.arange(0.0, 0.0151, 0.0005):
                e = fb[:, j] - np.interp(t - d, t, ref[:, j])
                rms = float(np.sqrt(np.mean(e * e)))
                if rms < best[0]:
                    best = (rms, d, float(np.max(np.abs(e))))
            print(f"J{j + 1:<3}{hold_err:>15.3f}°{best[1] * 1e3:>8.1f} ms{best[0]:>12.3f}°{best[2]:>13.2f}°")
        print("(feedback = node-ların STATUS mövqeyi, 0.01° addım; J5 açıq döngüdür, reduktor boşluğunu görmür)\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--loop", action="store_true", help="dayanmadan təkrar et")
    args, _ = ap.parse_known_args()
    rclpy.init()
    node = Demo()
    if not node.client.wait_for_server(timeout_sec=10.0):
        node.get_logger().error("arm_controller tapılmadı: arm.launch.py işləyirmi?")
        sys.exit(1)
    ok = True
    try:
        while rclpy.ok():
            ok = node.run_once()
            if not args.loop or not ok:
                break
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
