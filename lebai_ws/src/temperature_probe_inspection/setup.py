from glob import glob
from setuptools import find_packages, setup

package_name = 'temperature_probe_inspection'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='zhengshaolong',
    maintainer_email='shenyouyi123@gmail.com',
    description='Temperature inspection: serial reading, gauge photo, and data logging.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'temperature_serial_node = temperature_probe_inspection.temperature_serial_node:main',
            'gauge_photo_trigger = temperature_probe_inspection.gauge_photo_trigger:main',
            'temperature_inspection_logger = temperature_probe_inspection.temperature_inspection_logger:main',
        ],
    },
)
