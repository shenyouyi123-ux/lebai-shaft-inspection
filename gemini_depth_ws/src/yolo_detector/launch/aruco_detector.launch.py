from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    show_window_arg = DeclareLaunchArgument(
        'show_window', default_value='true',
        description='Show OpenCV detection window',
    )
    marker_size_arg = DeclareLaunchArgument(
        'marker_size_m', default_value='0.05',
        description='ArUco marker physical size in meters',
    )

    aruco_node = Node(
        package='yolo_detector',
        executable='aruco_detector',
        name='aruco_detector',
        output='screen',
        parameters=[{
            'show_window': LaunchConfiguration('show_window'),
            'marker_size_m': LaunchConfiguration('marker_size_m'),
        }],
    )

    return LaunchDescription([
        show_window_arg,
        marker_size_arg,
        aruco_node,
    ])
