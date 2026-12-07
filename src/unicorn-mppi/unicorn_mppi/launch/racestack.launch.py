"""MPPI as the Controller block of freshleesh/ur-racestack: estimator, MPPI and the obstacle adapter.

    ros2 launch unicorn_mppi racestack.launch.py map:=map_1127_1959 maps_root:=/work/unicorn-rs/cars/nuc14/maps

Needs the stack's sensors, static TF, localization (/car_state/odom) and drive gate; UNICORN_WS points at this
repository. Sensor mounts come from /tf_static.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('unicorn_mppi')
    passed = ('map', 'maps_root', 'speed_scale', 'speed_max', 'vehicle', 'friction', 'overrides', 'obstacle_topic')
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map folder with raceline/raceline.csv'),
        DeclareLaunchArgument('maps_root', description='folder of map folders'),
        DeclareLaunchArgument('speed_scale', default_value='0.3', description='x raceline speed'),
        DeclareLaunchArgument('speed_max', default_value='1.0',
                              description='[m/s] the drive gate\'s max_auto_speed, so MPPI plans what the gate passes'),
        DeclareLaunchArgument('vehicle', default_value='CAR'),
        DeclareLaunchArgument('friction', default_value='false'),
        DeclareLaunchArgument('overrides', default_value=os.path.join(share, 'config', 'racestack.yaml')),
        DeclareLaunchArgument('obstacle_topic', default_value='/obstacles/circles'),
        Node(package='unicorn_obstacle_adapter', executable='obstacle_adapter', name='obstacle_adapter',
             output='screen', parameters=[LaunchConfiguration('overrides'),
                                          {'output_topic': LaunchConfiguration('obstacle_topic')}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'mppi.launch.py')),
            launch_arguments={name: LaunchConfiguration(name) for name in passed}.items()),
    ])
