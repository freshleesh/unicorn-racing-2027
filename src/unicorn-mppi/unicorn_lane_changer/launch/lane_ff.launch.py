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
    # the simulated steering answers later than that of the car
    overlay = arg('ff_config') or (os.path.join(os.environ.get('UNICORN_WS', ''), 'src/unicorn-mppi/config/SIM/ff_controller.yaml')
                                   if common['use_sim_time'] else '')
    # the simulator's ground truth: exact centres, sent twice a second
    truth = arg('obstacle_topic').startswith('/sim/')
    obstacles = {'obstacle_surface_offset': 0.0, 'obstacle_confirm': 1, 'obstacle_forget': 1.5,
                 'avoidance.horizon': 8.0} if truth else {}
    if arg('obstacle_surface_offset'):
        obstacles['obstacle_surface_offset'] = float(arg('obstacle_surface_offset'))
    if arg('steering_use'):
        obstacles['transition.steering_use'] = float(arg('steering_use'))
    config = os.path.join(get_package_share_directory('unicorn_control'), 'config', 'ff_controller.yaml')
    return [
        Node(package='unicorn_lane_changer', executable='lane_changer', name='lane_changer', output='screen',
             parameters=[{**common, 'odom_topic': arg('odom_topic'), 'maps_root': arg('maps_root'),
                          'speed_scale': float(arg('speed_scale')), 'avoid': arg('avoid').lower() in ('1', 'true'),
                          'obstacle_topic': arg('obstacle_topic'), **obstacles}]),
        Node(package='unicorn_lane_changer', executable='ff_lane_controller', name='ff_controller',
             output='screen', parameters=[config] + ([overlay] if overlay else []) + [ff])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map folder with raceline/lanes (made by make_lanes)'),
        DeclareLaunchArgument('speed_scale', default_value='0.3', description='x line speed'),
        DeclareLaunchArgument('v_max', default_value='', description='[m/s]; empty: ff_controller.yaml'),
        DeclareLaunchArgument('avoid', default_value='true', description='go around or stop for static obstacles'),
        DeclareLaunchArgument('obstacle_topic', default_value='/obstacles/poses',
                              description='centres from obstacle_node, or /sim/gt_obstacles/poses'),
        DeclareLaunchArgument('obstacle_surface_offset', default_value='', description='[m] from the reported point to '
                              'the centre, away from the car; empty: 0.12 for obstacle_node, 0 for the ground truth'),
        DeclareLaunchArgument('steering_use', default_value='', description='share of 0.38 rad planned for turns after '
                              'braking and swerves, above 1 if the car turns tighter; empty: 1.2'),
        DeclareLaunchArgument('maps_root', default_value='', description='of the lanes; empty: $UNICORN_WS/maps'),
        DeclareLaunchArgument('ff_config', default_value='', description='yaml with values that replace ff_controller.yaml; '
                              'empty: config/SIM/ff_controller.yaml with use_sim_time, nothing on the car'),
        DeclareLaunchArgument('odom_topic', default_value='/locest/odometry'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=_nodes),
    ])
