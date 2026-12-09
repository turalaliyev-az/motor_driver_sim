"""Dərinlik kameraları ilə pick-and-place: robot (CAN node-ları) + səhnə simulyatoru + planlaşdırıcı + RViz.

  ros2 launch robot_arm_manipulation pick_place.launch.py                  # RViz ilə, bir dəfə
  ros2 launch robot_arm_manipulation pick_place.launch.py loop:=true       # dayanmadan təkrar (baxmaq üçün)
  ros2 launch robot_arm_manipulation pick_place.launch.py interp:=decoupled   # R³×SO(3) keçid
  ros2 launch robot_arm_manipulation pick_place.launch.py auto_start:=false   # yalnız səhnə və kameralar
  ros2 launch robot_arm_manipulation pick_place.launch.py drop:=0.01          # CAN stress testi ilə
  ros2 launch robot_arm_manipulation pick_place.launch.py scene:=hard         # çətin səhnə (maneələr + kənar)
  ros2 launch robot_arm_manipulation pick_place.launch.py camera:=fixed       # qol kamerasını söndür

İki kamera: sabit (eye-to-hand, dayaqda) və qol üzərində (eye-in-hand, biləkdə). Qol kamerası ilə
planlaşdırıcı çətin yerə yaxınlaşıb baxır, tutmanı yoxlayır; scene:=hard-da sabit kameranın görmədiyi
əşyanı axtarış süpürgəsi ilə tapır.

ROS domain: bu launch-dakı bütün node-lar default olaraq ROS_DOMAIN_ID=77-də işləyir. Səbəb: eyni maşında
başqa robot (məs. rover) domain 0-da öz /robot_description, /tf (onda da base_link var) və /joint_states
mövzularını nəşr edir — qarışsalar həm RViz, həm də simulyator səhv robotu görür.
Başqa terminaldan baxmaq üçün:  export ROS_DOMAIN_ID=77;  ros2 topic list
Mövcud domain-də işlətmək üçün:  domain_id:=""

Təkrar (eyni domain-də): ros2 service call /scene/reset std_srvs/srv/Trigger && ros2 run robot_arm_manipulation pick_place
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def domain(context):
    d = LaunchConfiguration("domain_id").perform(context).strip()
    if not d:
        return [LogInfo(msg=f"ROS_DOMAIN_ID: {os.environ.get('ROS_DOMAIN_ID', '0')} (dəyişdirilmədi)")]
    return [SetEnvironmentVariable("ROS_DOMAIN_ID", d),
            LogInfo(msg=f"ROS_DOMAIN_ID={d}: başqa terminaldan baxmaq üçün  export ROS_DOMAIN_ID={d}")]


def setup(context):
    cfg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    share = get_package_share_directory("robot_arm_manipulation")
    bringup = get_package_share_directory("robot_arm_bringup")
    scene = cfg("scene")
    camera = cfg("camera")
    scene_file = os.path.join(share, "config", "scene_hard.yaml" if scene == "hard" else "scene.yaml")
    camera_arm = "true" if camera == "both" else "false"
    return [
        # scoped: daxil edilən faylın arqumentləri (rviz:=false və s.) bu fayla sızmasın
        GroupAction(scoped=True, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "arm.launch.py")),
                launch_arguments={"can_interface": cfg("can_interface"), "drop": cfg("drop"),
                                  "gripper": "true", "moveit": "false", "rviz": "false",
                                  "camera_arm": camera_arm}.items()),
        ]),
        Node(package="robot_arm_manipulation", executable="world_sim", output="screen",
             parameters=[{"scene_file": scene_file, "camera_arm": camera_arm == "true"}]),
        Node(package="robot_arm_manipulation", executable="pick_place", output="screen",
             parameters=[{"auto_start": cfg("auto_start") == "true", "interp": cfg("interp"),
                          "loop": cfg("loop") == "true", "verify": cfg("verify") == "true",
                          "search_sweep": scene == "hard"}]),
        Node(package="rviz2", executable="rviz2", output="log", condition=IfCondition(cfg("rviz")),
             arguments=["-d", os.path.join(share, "rviz", "pick_place.rviz")]),
    ]


def generate_launch_description():
    L = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("domain_id", default_value="77",
                              description='bütün node-lar üçün ROS_DOMAIN_ID ("" = dəyişmə)'),
        DeclareLaunchArgument("can_interface", default_value="udp"),
        DeclareLaunchArgument("drop", default_value="0.0"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("auto_start", default_value="true"),
        DeclareLaunchArgument("loop", default_value="false", description="bitəndə səhnəni bərpa et, təkrarla"),
        DeclareLaunchArgument("interp", default_value="screw", description="screw | decoupled"),
        DeclareLaunchArgument("scene", default_value="normal",
                              description="normal (scene.yaml) | hard (scene_hard.yaml: maneələr, kənar)"),
        DeclareLaunchArgument("camera", default_value="both",
                              description="both: sabit + qol kamerası | fixed: yalnız sabit"),
        DeclareLaunchArgument("verify", default_value="true", description="qol kamerası ilə tutma yoxlaması"),
        OpaqueFunction(function=domain),
        OpaqueFunction(function=setup),
    ])
