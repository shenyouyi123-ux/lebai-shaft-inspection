"""
real_robot.launch.py — 真实硬件启动文件（带导轨可视化，不启动导轨控制器）

启动内容：
  1. lebai_driver robot_interface（机械臂驱动 + 夹爪 IO 服务）
  2. gripper_bridge_node（FollowJointTrajectory → SetGripper 桥接节点）
  3. robot_state_publisher（TF 树，使用带导轨 URDF）
  4. joint_state_publisher（为 rail_joint 提供固定状态值）
  5. move_group（MoveIt 规划核心，加载真实硬件控制器配置）
  6. rviz2（可视化）

用法：
  ros2 launch lebai_with_gripper_and_shaft_moveit_config real_robot.launch.py robot_ip:=10.20.17.1
"""

import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def load_yaml(package_name, file_path):
    pkg_path = get_package_share_directory(package_name)
    abs_path = os.path.join(pkg_path, file_path)
    with open(abs_path, "r") as f:
        return yaml.safe_load(f)


def generate_launch_description():
    # ── 参数声明 ──────────────────────────────────────────────────
    robot_ip_arg = DeclareLaunchArgument(
        "robot_ip",
        default_value="10.20.17.1",
        description="乐白机械臂控制器 IP 地址",
    )
    robot_ip = LaunchConfiguration("robot_ip")

    # ── 加载带导轨 URDF（导轨仅用于可视化）──────────────────────────
    urdf_path = os.path.join(
        get_package_share_directory("lebai_lm3_support"),
        "urdf",
        "lm3_with_gripper_and_shaft.urdf",
    )
    with open(urdf_path, "r") as f:
        robot_description_content = f.read()
    robot_description = {"robot_description": robot_description_content}

    # ── MoveIt 配置（使用无导轨 SRDF）────────────────────────────
    moveit_config_pkg = get_package_share_directory(
        "lebai_with_gripper_and_shaft_moveit_config"
    )

    srdf_path = os.path.join(moveit_config_pkg, "config", "lm3_with_shaft.srdf")
    with open(srdf_path, "r") as f:
        srdf_content = f.read()
    robot_description_semantic = {"robot_description_semantic": srdf_content}

    kinematics_yaml = load_yaml(
        "lebai_with_gripper_and_shaft_moveit_config", "config/kinematics.yaml"
    )
    robot_description_kinematics = {"robot_description_kinematics": kinematics_yaml}

    ompl_yaml = load_yaml(
        "lebai_with_gripper_and_shaft_moveit_config", "config/ompl_planning.yaml"
    )
    planning_pipelines = {
        "planning_pipelines": ["ompl"],
        "ompl": ompl_yaml,
    }

    joint_limits_yaml = load_yaml(
        "lebai_with_gripper_and_shaft_moveit_config", "config/joint_limits.yaml"
    )
    joint_limits = {"robot_description_planning": joint_limits_yaml}

    # ── 控制器配置 ────────────────────────────────────────────────
    controllers_yaml = load_yaml(
        "lebai_with_gripper_and_shaft_moveit_config",
        "config/moveit_controllers_real.yaml",
    )
    moveit_controllers = {
        "moveit_simple_controller_manager": controllers_yaml,
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
    }
    trajectory_execution = {
        "moveit_manage_controllers": True,
        "trajectory_execution.allowed_execution_duration_scaling": 1.2,
        "trajectory_execution.allowed_goal_duration_margin": 0.5,
        "trajectory_execution.allowed_start_tolerance": 0.01,
    }

    # ── 1. 乐白驱动（机械臂 + 夹爪 IO）──────────────────────────────
    lebai_driver_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare("lebai_driver"),
                "launch",
                "robot_interface.launch.py",
            ])
        ]),
        launch_arguments={
            "robot_ip": robot_ip,
            "has_gripper": "true",
        }.items(),
    )

    # ── 2. 夹爪桥接节点 ───────────────────────────────────────────
    gripper_bridge_node = Node(
        package="lebai_gripper_bridge",
        executable="gripper_bridge",
        name="gripper_bridge",
        output="screen",
        parameters=[{"robot_ip": robot_ip}],
    )

    # ── 3. robot_state_publisher ──────────────────────────────────
    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        respawn=True,
        output="screen",
        parameters=[robot_description],
    )

    # ── 4. rail_joint 固定状态发布（导轨无硬件，保持在初始位置）────
    rail_joint_publisher = Node(
        package="lebai_with_gripper_and_shaft_moveit_config",
        executable="rail_joint_publisher.py",
        name="rail_joint_publisher",
        output="log",
        parameters=[{"rail_position": 0.18}],
    )

    # ── 5. move_group ─────────────────────────────────────────────
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            planning_pipelines,
            joint_limits,
            trajectory_execution,
            moveit_controllers,
            {
                "publish_robot_description_semantic": True,
                "allow_trajectory_execution": True,
                "publish_planning_scene": True,
                "publish_geometry_updates": True,
                "publish_state_updates": True,
                "publish_transforms_updates": True,
                "monitor_dynamics": False,
            },
        ],
    )

    # ── 6. RViz2 ─────────────────────────────────────────────────
    rviz_config = os.path.join(moveit_config_pkg, "config", "moveit.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config],
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            planning_pipelines,
            joint_limits,
        ],
    )

    return LaunchDescription([
        robot_ip_arg,
        lebai_driver_node,
        gripper_bridge_node,
        rsp_node,
        rail_joint_publisher,
        move_group_node,
        rviz_node,
    ])

