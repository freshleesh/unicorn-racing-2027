"""Cartographer 2D mapping (run low level first).

    ros2 launch unicorn_slam cartographer_mapping.launch.py map:=my_track

Drive the track, then click RViz "2D Goal Pose" to finish the trajectory and save
~/unicorn_ws/maps/<map>/<map>.{pbstream,png,yaml} (auto-versioned, never overwrites).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    cfg = os.path.join(get_package_share_directory('unicorn_slam'), 'config')
    maps_root = LaunchConfiguration('maps_dir').perform(context)
    name = LaunchConfiguration('map').perform(context)
    return [
        Node(package='cartographer_ros', executable='cartographer_node', name='cartographer_node',
             output='screen',
             arguments=['-configuration_directory', cfg, '-configuration_basename', 'mapping_2d.lua'],
             remappings=[('scan', '/scan'), ('imu', '/microstrain/imu/data_raw')]),
        Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node',
             name='cartographer_occupancy_grid_node', output='screen',
             arguments=['-resolution', '0.05', '-publish_period_sec', '1.0']),
        Node(package='unicorn_slam', executable='finish_map', name='finish_map_node', output='screen',
             parameters=[{'map_name': name, 'maps_dir': os.path.join(maps_root, name)}]),
    ]


def generate_launch_description():
    ws = os.environ.get('UNICORN_WS', os.path.expanduser('~/unicorn_ws'))
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map name (folder under maps_dir)'),
        DeclareLaunchArgument('maps_dir', default_value=os.path.join(ws, 'maps')),
        OpaqueFunction(function=_nodes),
    ])
