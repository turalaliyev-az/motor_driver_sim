"""Dərinlik kamerası ilə pick-and-place: robot (CAN node-ları) + səhnə simulyatoru + planlaşdırıcı + RViz.

  ros2 launch robot_arm_manipulation pick_place.launch.py                  # RViz ilə, bir dəfə
  ros2 launch robot_arm_manipulation pick_place.launch.py loop:=true       # dayanmadan təkrar (baxmaq üçün)
  ros2 launch robot_arm_manipulation pick_place.launch.py interp:=decoupled   # R³×SO(3) keçid
  ros2 launch robot_arm_manipulation pick_place.launch.py auto_start:=false   # yalnız səhnə və kamera
  ros2 launch robot_arm_manipulation pick_place.launch.py drop:=0.01          # CAN stress testi ilə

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


def generate_launch_description():
    share = get_package_share_directory("robot_arm_manipulation")
    bringup = get_package_share_directory("robot_arm_bringup")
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
        OpaqueFunction(function=domain),
        # scoped: daxil edilən faylın arqumentləri (rviz:=false və s.) bu fayla sızmasın
        GroupAction(scoped=True, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "arm.launch.py")),
                launch_arguments={"can_interface": L("can_interface"), "drop": L("drop"), "gripper": "true",
                                  "moveit": "false", "rviz": "false"}.items()),
        ]),
        Node(package="robot_arm_manipulation", executable="world_sim", output="screen"),
        Node(package="robot_arm_manipulation", executable="pick_place", output="screen",
             parameters=[{"auto_start": L("auto_start"), "interp": L("interp"), "loop": L("loop")}]),
        Node(package="rviz2", executable="rviz2", output="log", condition=IfCondition(L("rviz")),
             arguments=["-d", os.path.join(share, "rviz", "pick_place.rviz")]),
    ])
