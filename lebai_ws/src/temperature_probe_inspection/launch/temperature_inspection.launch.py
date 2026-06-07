import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('temperature_probe_inspection')
    default_params = os.path.join(pkg_dir, 'config', 'temperature_inspection_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Path to the parameters YAML file',
        ),
        DeclareLaunchArgument(
            'simulate',
            default_value='true',
            description='Use simulated temperature data (no serial hardware needed)',
        ),
        Node(
            package='temperature_probe_inspection',
            executable='temperature_serial_node',
            name='temperature_serial_node',
            parameters=[
                LaunchConfiguration('params_file'),
                {'simulate': LaunchConfiguration('simulate')},
            ],
            output='screen',
        ),
        Node(
            package='temperature_probe_inspection',
            executable='gauge_photo_trigger',
            name='gauge_photo_trigger',
            parameters=[LaunchConfiguration('params_file')],
            output='screen',
        ),
        Node(
            package='temperature_probe_inspection',
            executable='temperature_inspection_logger',
            name='temperature_inspection_logger',
            parameters=[LaunchConfiguration('params_file')],
            output='screen',
        ),
    ])
