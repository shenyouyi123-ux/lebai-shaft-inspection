"""
demo.launch.py — MoveIt 仿真启动文件

支持选择带导轨或不带导轨两种场景：
  - use_rail:=true   带导轨，包含 manipulator + gripper + rail 三个规划组（默认）
  - use_rail:=false  不带导轨，只有 manipulator + gripper 两个规划组

用法：
  ros2 launch lebai_with_gripper_and_shaft_moveit_config demo.launch.py
  ros2 launch lebai_with_gripper_and_shaft_moveit_config demo.launch.py use_rail:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def launch_setup(context, *args, **kwargs):
    use_rail_str = LaunchConfiguration("use_rail").perform(context)
    use_rail = use_rail_str.lower() in ("true", "1", "yes", "on")

    pkg_name = "lebai_with_gripper_and_shaft_moveit_config"
    pkg_share = get_package_share_directory(pkg_name)

    builder = MoveItConfigsBuilder(
        "lm3_with_shaft",
        package_name=pkg_name,
    ).planning_pipelines(pipelines=["ompl"])

    if use_rail:
        ros2_controllers_file = "config/ros2_controllers.yaml"
        moveit_controllers_file = "config/moveit_controllers.yaml"
    else:
        builder = builder.robot_description(file_path="config/lm3_with_shaft_no_rail.urdf")
        builder = builder.robot_description_semantic(file_path="config/lm3_with_shaft_no_rail.srdf")
        ros2_controllers_file = "config/ros2_controllers_no_rail.yaml"
        moveit_controllers_file = "config/moveit_controllers_no_rail.yaml"

    builder = builder.trajectory_execution(file_path=moveit_controllers_file)

    moveit_config = builder.to_moveit_configs()

    nodes = []

    # robot_state_publisher
    nodes.append(Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="log",
        parameters=[moveit_config.robot_description],
    ))

    # move_group
    nodes.append(Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict()],
    ))

    # RViz
    rviz_config = os.path.join(pkg_share, "config", "moveit.rviz")
    nodes.append(Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
        ],
    ))

    # ros2_control_node
    nodes.append(Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            moveit_config.robot_description,
            os.path.join(pkg_share, ros2_controllers_file),
        ],
    ))

    # Spawn controllers
    controller_names = ["manipulator_controller", "gripper_controller", "joint_state_broadcaster"]
    if use_rail:
        controller_names.insert(2, "rail_controller")

    for controller in controller_names:
        nodes.append(Node(
            package="controller_manager",
            executable="spawner",
            arguments=[controller],
            output="screen",
        ))

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "use_rail",
            default_value="true",
            description="是否启用导轨（true=带导轨，false=不带导轨）",
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value="true",
            description="是否启动 RViz",
        ),
        OpaqueFunction(function=launch_setup),
    ])
