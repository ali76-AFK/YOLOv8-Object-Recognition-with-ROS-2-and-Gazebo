import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'conveyor_yolo'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Gazebo conveyor + overhead camera + YOLOv8 detection',
    license='MIT',
    entry_points={
        'console_scripts': [
            'conveyor_spawner = conveyor_yolo.spawner:main',
            'yolo_detector = conveyor_yolo.detector:main',
            'dataset_collector = conveyor_yolo.collector:main',
        ],
    },
)
