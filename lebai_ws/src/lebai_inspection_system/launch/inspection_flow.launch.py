import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    inspection_pkg = get_package_share_directory('lebai_inspection_system')
    temp_pkg = get_package_share_directory('temperature_probe_inspection')

    default_points = os.path.join(inspection_pkg, 'config', 'inspection_flow_points.yaml')
    default_temp_params = os.path.join(temp_pkg, 'config', 'temperature_inspection_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='10.20.17.1'),
        DeclareLaunchArgument('points_file', default_value=default_points),
        DeclareLaunchArgument('auto_start_temp', default_value='true'),

        # 温度采集节点（串口 + 拍照 + 记录）
        Node(
            package='temperature_probe_inspection',
            executable='temperature_serial_node',
            name='temperature_serial_node',
            parameters=[default_temp_params, {'simulate': True}],
            output='screen',
        ),
        Node(
            package='temperature_probe_inspection',
            executable='gauge_photo_trigger',
            name='gauge_photo_trigger',
            parameters=[default_temp_params],
            output='screen',
        ),
        Node(
            package='temperature_probe_inspection',
            executable='temperature_inspection_logger',
            name='temperature_inspection_logger',
            parameters=[default_temp_params],
            output='screen',
        ),

        # 巡检流程编排节点
        Node(
            package='lebai_inspection_system',
            executable='inspection_flow',
            name='inspection_flow',
            parameters=[{
                'points_file': LaunchConfiguration('points_file'),
                'arm_controller_name': 'lebai_trajectory_controller',
                'gripper_controller_name': 'gripper_bridge_controller',
                'arm_action_name': '/lebai_trajectory_controller',
                'gripper_action_name': '/gripper_bridge_controller/follow_joint_trajectory',
                'max_joint_speed': 0.5,
                'min_move_duration_sec': 3.0,
                'detection_timeout_sec': 10.0,
                'aruco_trigger_id': 0,
            }],
            output='screen',
        ),

        # 巡检日志记录
        Node(
            package='lebai_inspection_system',
            executable='inspection_logger',
            name='inspection_logger',
            parameters=[{'output_file': '/tmp/lebai_inspection_flow.jsonl'}],
            output='screen',
        ),
    ])
