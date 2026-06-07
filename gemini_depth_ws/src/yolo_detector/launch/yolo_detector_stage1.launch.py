import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULT_MODEL_PATH = os.path.expanduser(
    '~/lebai-shaft-inspection/gemini_depth_ws/'
    'runs_detect/inspection_3class/weights/best.pt'
)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'model_path',
            default_value=DEFAULT_MODEL_PATH,
            description='YOLO 模型路径',
        ),
        DeclareLaunchArgument(
            'target_class',
            default_value='cube',
            description='需要显示的目标类别',
        ),
        DeclareLaunchArgument(
            'confidence',
            default_value='0.5',
            description='检测置信度阈值',
        ),
        DeclareLaunchArgument(
            'imgsz',
            default_value='1280',
            description='YOLO 推理输入尺寸',
        ),
        DeclareLaunchArgument(
            'show_window',
            default_value='true',
            description='是否显示可视化窗口',
        ),
        Node(
            package='yolo_detector',
            executable='yolo_detector_stage1',
            name='yolo_detector_stage1',
            output='screen',
            parameters=[{
                'model_path': LaunchConfiguration('model_path'),
                'target_class': LaunchConfiguration('target_class'),
                'confidence': LaunchConfiguration('confidence'),
                'imgsz': LaunchConfiguration('imgsz'),
                'show_window': LaunchConfiguration('show_window'),
            }],
        ),
    ])
