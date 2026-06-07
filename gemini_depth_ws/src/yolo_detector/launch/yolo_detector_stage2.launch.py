import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULT_MODEL_PATH = os.path.expanduser(
    '~/lebai-shaft-inspection/gemini_depth_ws/'
    'runs_detect/inspection_3class/weights/best.pt'
)
DEFAULT_T_CAM2HAND_PATH = os.path.expanduser(
    '~/lebai-shaft-inspection/calibration/biaoding3/result.yaml'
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
            default_value='0.15',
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
        DeclareLaunchArgument(
            'depth_topic',
            default_value='/camera/depth/image_raw',
            description='主深度图话题',
        ),
        DeclareLaunchArgument(
            'aligned_depth_topic',
            default_value='/camera/aligned_depth_to_color/image_raw',
            description='对齐深度图话题，可为空',
        ),
        DeclareLaunchArgument(
            'static_base_transform_path',
            default_value='',
            description='静态 camera_to_base 4x4 变换矩阵路径，可为 .npy/.yaml',
        ),
        DeclareLaunchArgument(
            'enable_robot',
            default_value='true',
            description='是否连接机械臂以计算 base 坐标',
        ),
        DeclareLaunchArgument(
            'robot_ip',
            default_value='10.20.17.1',
            description='机械臂 IP',
        ),
        DeclareLaunchArgument(
            't_cam2hand_path',
            default_value=DEFAULT_T_CAM2HAND_PATH,
            description='手眼标定结果路径，可为 .npy/.yaml',
        ),
        Node(
            package='yolo_detector',
            executable='yolo_detector_stage2',
            name='yolo_detector_stage2',
            output='screen',
            parameters=[{
                'model_path': LaunchConfiguration('model_path'),
                'target_class': LaunchConfiguration('target_class'),
                'confidence': LaunchConfiguration('confidence'),
                'imgsz': LaunchConfiguration('imgsz'),
                'show_window': LaunchConfiguration('show_window'),
                'depth_topic': LaunchConfiguration('depth_topic'),
                'aligned_depth_topic': LaunchConfiguration('aligned_depth_topic'),
                'static_base_transform_path': LaunchConfiguration('static_base_transform_path'),
                'enable_robot': LaunchConfiguration('enable_robot'),
                'robot_ip': LaunchConfiguration('robot_ip'),
                't_cam2hand_path': LaunchConfiguration('t_cam2hand_path'),
            }],
        ),
    ])
