"""Rəqəmsal əkiz: Gazebo (qolun dinamikası + hər oynaqda virtual sürücü lövhəsi) + CAN + RViz.

  # Kartezian proqram (master_demo -c) dövrlə, Gazebo GUI + RViz:
  ros2 launch robot_arm_gazebo gazebo.launch.py
  # MoveIt 2 + ros2_control (CAN üzərindən), node-lar Gazebo-da:
  ros2 launch robot_arm_gazebo gazebo.launch.py master:=moveit
  # Müqayisə: reduktor boşluğunun kompensasiyası söndürülüb:
  ros2 launch robot_arm_gazebo gazebo.launch.py backlash_comp:=false
  # GUI-siz (yalnız server) və ya RViz-siz:
  ros2 launch robot_arm_gazebo gazebo.launch.py gui:=false rviz:=false

RViz-də üç qol üst-üstədir:
  boz, şəffaf  — komanda (master-in CAN-a göndərdiyi, can_monitor STREAM-dən oxuyur)       cmd/...
  rəngli       — həqiqi (Gazebo: kütlə, qravitasiya, reduktor boşluğu, sürtünmə)            truth/...
  yaşıl, şəffaf— ölçülən (node-ların STATUS-u: encoderlər)                                 ...
və alət ucunun yolları: boz komanda, mavi həqiqi, yaşıl ölçülən, narıncı — həqiqinin ideal yoldan
meyli N dəfə böyüdülmüş (magnify). Mətn: yoldan meyl, izləmə xətası, dayanma xətası (mm).
"""
import os
import re

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

TRUTH_GZ_TOPIC = "/arm/truth/joint_state"


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    gui, rviz = arg("gui") == "true", arg("rviz") == "true"
    master, can_if, comp, gripper = arg("master"), arg("can_interface"), arg("backlash_comp"), arg("gripper")
    share = get_package_share_directory("robot_arm_gazebo")
    can_bin = os.path.join(get_package_prefix("robot_arm_can"), "lib", "robot_arm_can")

    urdf = xacro.process_file(os.path.join(share, "urdf", "robot_arm_gz.urdf.xacro"),
                              mappings={"can_interface": can_if, "backlash_comp": comp,
                                        "gripper": gripper}).toxml()
    # RViz üçün eyni qol (plaginsiz, kamerasız): komanda və ölçülən nüsxələr
    desc_share = get_package_share_directory("robot_arm_description")
    urdf_view = xacro.process_file(os.path.join(desc_share, "urdf", "robot_arm.urdf.xacro"),
                                   mappings={"use_mock": "true", "camera": "false", "gripper": gripper}).toxml()
    tint = lambda u, rgba: re.sub(r'rgba="[^"]*"', f'rgba="{rgba}"', u)  # noqa: E731
    urdf_cmd, urdf_meas = tint(urdf_view, "0.75 0.77 0.80 1"), tint(urdf_view, "0.20 0.85 0.40 1")

    gz_args = ("" if gui else "-s ") + "-r " + os.path.join(share, "worlds", "arm.sdf")
    actions = [
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH",
                               os.pathsep.join(filter(None, [os.path.join(get_package_prefix("robot_arm_gazebo"),
                                                                          "lib"),
                                                             os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "")]))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("ros_gz_sim"), "launch",
                                                       "gz_sim.launch.py")),
            launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items()),
        # həqiqi qol: Gazebo-nun oynaqları -> /truth/joint_states -> truth/... TF
        Node(package="robot_state_publisher", executable="robot_state_publisher", namespace="truth",
             parameters=[{"robot_description": urdf, "frame_prefix": "truth/"}], output="log"),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-world", "arm", "-topic", "/truth/robot_description", "-name", "robot_arm"]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="log",
             arguments=[TRUTH_GZ_TOPIC + "@sensor_msgs/msg/JointState[gz.msgs.Model"],
             remappings=[(TRUTH_GZ_TOPIC, "/truth/joint_states")]),
        # komanda qolu: can_monitor STREAM-dən /cmd/joint_states yayımlayır
        Node(package="robot_state_publisher", executable="robot_state_publisher", namespace="cmd",
             parameters=[{"robot_description": urdf_cmd, "frame_prefix": "cmd/"}], output="log"),
        Node(package="tf2_ros", executable="static_transform_publisher", output="log",
             arguments=["--frame-id", "world", "--child-frame-id", "truth/world"]),
        Node(package="tf2_ros", executable="static_transform_publisher", output="log",
             arguments=["--frame-id", "world", "--child-frame-id", "cmd/world"]),
        Node(package="robot_arm_can", executable="can_monitor", output="screen",
             parameters=[{"can_interface": can_if, "publish_measured": master != "moveit",
                          "magnify": float(arg("magnify"))}]),
    ]
    if master != "moveit":
        # ölçülən qol (node-ların STATUS-u): can_monitor -> /joint_states
        actions.append(Node(package="robot_state_publisher", executable="robot_state_publisher",
                            parameters=[{"robot_description": urdf_meas}], output="log"))
    if master == "cart":
        # Kartezian proqram dövrlə: qol modeli yarandıqdan sonra başlayır, hər dövrdən sonra 3 s fasilə
        demo = os.path.join(can_bin, "master_demo")
        loop = f"while true; do {demo} -i {can_if} -c; sleep 3; done" if arg("loop") == "true" else \
            f"{demo} -i {can_if} -c"
        actions.append(TimerAction(period=float(arg("start_delay")), actions=[
            ExecuteProcess(cmd=["bash", "-c", loop], name="master_demo", output="screen")]))
    elif master == "moveit":
        actions.append(TimerAction(period=float(arg("start_delay")), actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("robot_arm_bringup"),
                                                       "launch", "arm.launch.py")),
            launch_arguments={"can_interface": can_if, "emulator": "false", "gripper": gripper,
                              "rviz": "true" if rviz else "false"}.items())]))
    if rviz:
        actions.append(Node(package="rviz2", executable="rviz2", output="log",
                            arguments=["-d", os.path.join(share, "rviz", "gazebo.rviz")]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("master", default_value="cart",
                              description="cart: master_demo -c (Kartezian proqram); moveit: ros2_control + MoveIt; "
                                          "none: master yoxdur (öz master-inizi qoşun)"),
        DeclareLaunchArgument("gui", default_value="true", description="Gazebo GUI"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("can_interface", default_value="udp", description="udp, vcan0, can0"),
        DeclareLaunchArgument("backlash_comp", default_value="true",
                              description="node-larda reduktor boşluğunun kompensasiyası (firmware/backlash.c)"),
        DeclareLaunchArgument("gripper", default_value="true", description="tutucu: CAN node 7"),
        DeclareLaunchArgument("loop", default_value="true", description="master:=cart — proqramı təkrarla"),
        DeclareLaunchArgument("start_delay", default_value="6.0",
                              description="s: Gazebo və qol modeli yarananadək master-i gözlət"),
        DeclareLaunchArgument("magnify", default_value="20.0",
                              description="RViz: həqiqi alət ucunun yoldan meylini neçə dəfə böyüt"),
        OpaqueFunction(function=setup),
    ])
