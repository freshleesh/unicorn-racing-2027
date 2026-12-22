"""Lane changer + team ff controller: ros2 launch unicorn_lane_changer lane_ff.launch.py map:=map_1127_1959

Both read the localization directly (/locest/odometry). Do not start another controller on /drive.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    common = {'map': arg('map'), 'use_sim_time': arg('use_sim_time').lower() in ('1', 'true')}
    ff = {**common, 'pose_topic': arg('odom_topic'), 'speed_scale': float(arg('speed_scale'))}
    if arg('v_max'):
        ff['v_max'] = float(arg('v_max'))
    config = os.path.join(get_package_share_directory('unicorn_control'), 'config', 'ff_controller.yaml')
    return [
        Node(package='unicorn_lane_changer', executable='lane_changer', name='lane_changer', output='screen',
             parameters=[{**common, 'odom_topic': arg('odom_topic')}]),
        Node(package='unicorn_lane_changer', executable='ff_lane_controller', name='ff_controller',
             output='screen', parameters=[config, ff])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map folder with raceline/lanes (made by make_lanes)'),
        DeclareLaunchArgument('speed_scale', default_value='0.3', description='x line speed'),
        DeclareLaunchArgument('v_max', default_value='', description='[m/s]; empty: ff_controller.yaml'),
        DeclareLaunchArgument('odom_topic', default_value='/locest/odometry'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=_nodes),
    ])
