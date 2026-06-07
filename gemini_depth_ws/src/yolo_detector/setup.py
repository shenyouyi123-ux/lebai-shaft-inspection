from setuptools import setup
import os
from glob import glob

package_name = 'yolo_detector'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='shenyouyi123-ux',
    maintainer_email='shenyouyi123@gmail.com',
    description='YOLOv8 object detection node for Gemini depth camera',
    license='MIT',
    entry_points={
        'console_scripts': [
            'yolo_detector_node = yolo_detector.yolo_detector_node:main',
            'yolo_detector_stage1 = yolo_detector.yolo_detector_stage1:main',
            'yolo_detector_stage2 = yolo_detector.yolo_detector_stage2:main',
            'aruco_detector = yolo_detector.aruco_detector:main',
        ],
    },
)
