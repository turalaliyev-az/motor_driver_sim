"""Robot qolu: ros2_control (bizim CAN protokolu) + MoveIt 2 + RViz.

  # Virtual node-larla, vcan-sız (UDP üzərindən CAN emulyasiyası):
  ros2 launch robot_arm_bringup arm.launch.py
  # Virtual CAN ilə (əvvəlcə: tools/can_up.sh vcan0):
  ros2 launch robot_arm_bringup arm.launch.py can_interface:=vcan0
  # Real robot (USB-CAN adapter, emulyatorsuz):
  ros2 launch robot_arm_bringup arm.launch.py can_interface:=can0 emulator:=false
  # Stress testi: hər node çərçivələrin 1%-ni atır:
  ros2 launch robot_arm_bringup arm.launch.py drop:=0.01
  # Tutucusuz (yalnız 6 oynaq):
  ros2 launch robot_arm_bringup arm.launch.py gripper:=false
"""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    can_if, use_mock, drop = arg("can_interface"), arg("use_mock"), arg("drop")
    emulator, rviz, moveit, gripper = (arg(n) == "true" for n in ("emulator", "rviz", "moveit", "gripper"))

    desc_share = get_package_share_directory("robot_arm_description")
    share = get_package_share_directory("robot_arm_bringup")
    camera_arm = arg("camera_arm")
    mc = (
        MoveItConfigsBuilder("robot_arm", package_name="robot_arm_bringup")
        .robot_description(
            file_path=os.path.join(desc_share, "urdf", "robot_arm.urdf.xacro"),
            mappings={"can_interface": can_if, "use_mock": use_mock, "gripper": str(gripper).lower(),
                      "camera_arm": camera_arm},
        )
        .robot_description_semantic(file_path="config/robot_arm.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .planning_scene_monitor(publish_robot_description=True, publish_robot_description_semantic=True)
        .to_moveit_configs()
    )

    actions = []
    if emulator and use_mock != "true":
        emu = os.path.join(get_package_prefix("robot_arm_can"), "lib", "robot_arm_can", "node_emu")
        cmd = [emu, "-i", can_if] + (["-d", drop] if float(drop) > 0.0 else []) + (["-g"] if gripper else [])
        actions.append(ExecuteProcess(cmd=cmd, name="node_emu", output="screen"))

    actions += [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[mc.robot_description], output="log"),
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[os.path.join(share, "config", "ros2_controllers.yaml")],
             remappings=[("~/robot_description", "/robot_description")], output="screen"),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "-c", "/controller_manager"], output="screen"),
        Node(package="controller_manager", executable="spawner",
             arguments=["arm_controller", "-c", "/controller_manager"], output="screen"),
    ]
    if gripper:
        actions.append(Node(package="controller_manager", executable="spawner",
                            arguments=["gripper_controller", "-c", "/controller_manager"], output="screen"))
    if moveit:
        actions.append(Node(package="moveit_ros_move_group", executable="move_group",
                            parameters=[mc.to_dict()], output="screen"))
    if rviz:
        actions.append(Node(
            package="rviz2", executable="rviz2", output="log",
            arguments=["-d", os.path.join(share, "rviz", "moveit.rviz" if moveit else "arm.rviz")],
            parameters=[mc.robot_description, mc.robot_description_semantic, mc.robot_description_kinematics,
                        mc.planning_pipelines, mc.joint_limits]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("can_interface", default_value="udp",
                              description="udp (test, sudo lazım deyil), vcan0 və ya can0"),
        DeclareLaunchArgument("emulator", default_value="true",
                              description="node_emu: 6 virtual sürücü (firmware + motor modeli)"),
        DeclareLaunchArgument("use_mock", default_value="false",
                              description="true: CAN-sız mock aparat (yalnız proqram yoxlaması)"),
        DeclareLaunchArgument("drop", default_value="0.0",
                              description="emulyatorda hər node-un atdığı çərçivə payı (stress testi)"),
        DeclareLaunchArgument("gripper", default_value="true",
                              description="tutucu: CAN node 7 (step motor + vint)"),
        DeclareLaunchArgument("camera_arm", default_value="true",
                              description="qol üzərində dərinlik kamerası (eye-in-hand, URDF-ə daxil edilir)"),
        DeclareLaunchArgument("moveit", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        OpaqueFunction(function=setup),
    ])
