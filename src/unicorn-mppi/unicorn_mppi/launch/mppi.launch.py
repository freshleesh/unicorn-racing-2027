"""MPPI stack: state estimator (or the simulator's true state) + MPPI node, output on /drive.

    ros2 launch unicorn_mppi mppi.launch.py map:=map_1127_1959 [speed_scale:=0.3] [vehicle:=CAR]

Needs low_level (cmd_gate, VESC, GL-5, IMU) and a localization publishing /locest/odometry.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    flag = lambda name: arg(name).lower() in ('1', 'true')  # noqa: E731
    sim_time = flag('use_sim_time')
    state_source = arg('state_source')
    if state_source not in ('estimate', 'truth'):
        raise RuntimeError(f'state_source:={state_source} (estimate | truth)')
    friction = flag('friction')
    odom = '/state_estimator/odom' if state_source == 'estimate' else '/sim/odom_truth'
    params = {
        'vehicle': arg('vehicle'), 'surface': arg('surface'), 'map': arg('map'),
        'apply_delay': float(arg('apply_delay')), 'reference_speed_scale': float(arg('speed_scale')),
        'odom_topic': odom, 'obstacle_topic': arg('obstacle_topic'),
        'use_obstacles': flag('use_obstacles'), 'use_dynamics_estimate': friction,
        'publish_candidates': flag('candidates'), 'use_sim_time': sim_time}
    nodes = [Node(package='unicorn_mppi', executable='mppi_node', name='mppi', output='screen',
                  parameters=[arg('params'), params])]
    if state_source == 'estimate':
        nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('unicorn_state_estimation'), 'launch', 'state_estimator.launch.py')),
            launch_arguments={'vehicle': arg('vehicle'), 'surface': arg('surface'),
                              'apply_delay': arg('apply_delay'), 'use_sim_time': arg('use_sim_time')}.items()))
    if friction:
        nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('unicorn_friction_estimation'), 'launch', 'friction_estimator.launch.py')),
            launch_arguments={'vehicle': arg('vehicle'), 'surface': arg('surface'), 'odom_topic': odom,
                              'apply_delay': arg('apply_delay'), 'use_sim_time': arg('use_sim_time')}.items()))
    return nodes


def generate_launch_description():
    share = get_package_share_directory('unicorn_mppi')
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map folder with raceline/raceline.csv'),
        DeclareLaunchArgument('vehicle', default_value='CAR', description='folder under src/unicorn-mppi/config'),
        DeclareLaunchArgument('surface', default_value='default'),
        DeclareLaunchArgument('speed_scale', default_value='0.3', description='x raceline speed'),
        DeclareLaunchArgument('apply_delay', default_value='0.02',
                              description='[s] time from the MPPI cycle to the command acting on the car (includes the cmd_gate tick)'),
        DeclareLaunchArgument('state_source', default_value='estimate', description='estimate | truth (simulator only)'),
        DeclareLaunchArgument('use_obstacles', default_value='true'),
        DeclareLaunchArgument('obstacle_topic', default_value='/obstacles/poses'),
        DeclareLaunchArgument('friction', default_value='false', description='run the friction estimator and let MPPI use it'),
        DeclareLaunchArgument('candidates', default_value='false', description='publish /mppi/candidates'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'mppi.yaml')),
        OpaqueFunction(function=_nodes),
    ])
