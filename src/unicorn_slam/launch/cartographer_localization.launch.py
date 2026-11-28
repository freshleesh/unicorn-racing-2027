"""Cartographer 2D pure localization on a saved map (run low level first).

    ros2 launch unicorn_slam cartographer_localization.launch.py map:=my_track

Runs on its own TF tree so it can run together with KISS-ICP (which owns map -> base_link):
  map -(static)-> carto_map -(carto_tf_bridge)-> carto_base_link
map -> carto_map: carto_tf_bridge fits the two mapping trajectories (same bag) on first launch
and caches it in maps/<map>/carto_to_glim.yaml (align_maps).
/carto/map: the saved grid (<map>.yaml) in carto_map; /map_carto: Cartographer's live grid;
/carto_loc/pose: the Cartographer base_link pose in the GLIM map frame.
Set the start pose with RViz "2D Pose Estimate" (/initialpose) if global localization fails.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node



def _nodes(context):
    cfg = os.path.join(get_package_share_directory('unicorn_slam'), 'config')
    name = LaunchConfiguration('map').perform(context)
    d = os.path.join(LaunchConfiguration('maps_dir').perform(context), name)
    pbstream = os.path.join(d, f'{name}.pbstream')
    yaml_file = os.path.join(d, f'{name}.yaml')
    for f in (pbstream, yaml_file):
        if not os.path.exists(f):
            raise RuntimeError(f'missing map file: {f}')
    return [
        Node(package='unicorn_slam', executable='carto_tf_bridge', name='carto_tf_bridge', output='screen',
             parameters=[{'map_dir': d, 'map_name': name}]),
        Node(package='nav2_map_server', executable='map_server', name='carto_map_server', output='screen',
             parameters=[{'yaml_filename': yaml_file, 'topic_name': '/carto/map', 'frame_id': 'carto_map'}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='carto_map_lifecycle', output='screen',
             parameters=[{'autostart': True, 'node_names': ['carto_map_server']}]),
        Node(package='cartographer_ros', executable='cartographer_node', name='cartographer_node',
             output='screen',
             arguments=['-configuration_directory', cfg, '-configuration_basename', 'localization_2d.lua',
                        '-load_state_filename', pbstream],
             remappings=[('scan', '/scan'), ('imu', '/microstrain/imu/data_raw')]),
        Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node',
             name='cartographer_occupancy_grid_node', output='screen',
             arguments=['-resolution', '0.05', '-publish_period_sec', '1.0'],
             remappings=[('map', '/map_carto')]),
        Node(package='unicorn_slam', executable='set_initial_pose', name='set_initial_pose_node',
             output='screen', parameters=[{'config_dir': cfg, 'config_base': 'localization_2d.lua'}]),
    ]


def generate_launch_description():
    ws = os.environ.get('UNICORN_WS', os.path.expanduser('~/unicorn_ws'))
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map name (folder under maps_dir)'),
        DeclareLaunchArgument('maps_dir', default_value=os.path.join(ws, 'maps')),
        OpaqueFunction(function=_nodes),
    ])
