import os

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

DEFAULT_MODEL_PATH = os.path.expanduser(
    '~/lebai-shaft-inspection/gemini_depth_ws/'
    'runs_detect/inspection_3class/weights/best.pt'
)
DEFAULT_T_CAM2HAND_PATH = os.path.expanduser(
    '~/lebai-shaft-inspection/calibration/biaoding3/result.yaml'
)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model_path', default_value=DEFAULT_MODEL_PATH,
                              description='YOLOv8 模型路径'),
        DeclareLaunchArgument('target_class', default_value='cube',
                              description='需要发布坐标的目标类别名'),
        DeclareLaunchArgument('confidence', default_value='0.5',
                              description='检测置信度阈值'),
        DeclareLaunchArgument('show_window', default_value='true',
                              description='是否显示检测窗口'),
        DeclareLaunchArgument('imgsz', default_value='1280',
                              description='YOLO 推理输入尺寸'),
        DeclareLaunchArgument('enable_robot', default_value='false',
                              description='是否连接机械臂'),
        DeclareLaunchArgument('t_cam2hand_path', default_value=DEFAULT_T_CAM2HAND_PATH,
                      description='手眼外参路径，支持 .npy/.yaml'),

        Node(
            package='yolo_detector',
            executable='yolo_detector_node',
            name='yolo_detector',
            output='screen',
            parameters=[{
                'model_path': LaunchConfiguration('model_path'),
                'target_class': LaunchConfiguration('target_class'),
                'confidence': LaunchConfiguration('confidence'),
                'show_window': LaunchConfiguration('show_window'),
                'imgsz': LaunchConfiguration('imgsz'),
                'enable_robot': LaunchConfiguration('enable_robot'),
                't_cam2hand_path': LaunchConfiguration('t_cam2hand_path'),
            }]
        )
    ])
