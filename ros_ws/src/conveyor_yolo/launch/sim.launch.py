import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    pkg = get_package_share_directory('conveyor_yolo')
    world = os.path.join(pkg, 'worlds', 'conveyor_world.sdf')
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    gz_args = f'-r {world}' + (' -s --headless-rendering' if headless else '')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ])

    sim_time = {'use_sim_time': True}
    spawner = TimerAction(period=8.0, actions=[Node(
        package='conveyor_yolo', executable='conveyor_spawner', output='screen',
        parameters=[sim_time, {'speed': LaunchConfiguration('speed'),
                               'interval': LaunchConfiguration('interval')}])])
    detector = Node(
        package='conveyor_yolo', executable='yolo_detector', output='screen',
        condition=IfCondition(LaunchConfiguration('detect')),
        parameters=[sim_time, {'model': LaunchConfiguration('model')}])
    collector = Node(
        package='conveyor_yolo', executable='dataset_collector', output='screen',
        condition=IfCondition(LaunchConfiguration('collect')),
        parameters=[sim_time])
    return [sim, bridge, spawner, detector, collector]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('detect', default_value='true'),
        DeclareLaunchArgument('collect', default_value='false'),
        DeclareLaunchArgument('model', default_value='/data/runs/conveyor/weights/best.pt'),
        DeclareLaunchArgument('speed', default_value='0.25'),
        DeclareLaunchArgument('interval', default_value='2.0'),
        OpaqueFunction(function=setup),
    ])
