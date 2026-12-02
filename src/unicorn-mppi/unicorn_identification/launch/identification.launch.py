"""Run the identification maneuvers and record the bag.

Car:  low_level (cmd_gate, VESC, GL-5, IMU) and a localization must run; set the gate to auto yourself.
Sim:  unicorn_gz_bringup identification_sim.launch.py includes this with mode:=sim.

    ros2 launch unicorn_identification identification.launch.py vehicle:=CAR mode:=car bag:=/data/ident_1
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TOPICS = ['/drive', '/vesc/ackermann_cmd', '/vesc/sensors/core', '/vesc/odom', '/microstrain/imu/data',
          '/locest/odometry', '/state_estimator/odom', '/state_estimator/diagnostics', '/cmd_gate/mode',
          '/ident/segment', '/ident/meta', '/sim/gt_state', '/tf', '/tf_static', '/clock']


def _nodes(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    flag = lambda name: arg(name).lower() in ('1', 'true')  # noqa: E731
    mode = arg('mode')
    if mode not in ('car', 'sim'):
        raise RuntimeError(f'mode:={mode} (car | sim)')
    sim_time = flag('use_sim_time')
    share = get_package_share_directory('unicorn_identification')
    runner = Node(
        package='unicorn_identification', executable='maneuver_runner.py', name='maneuver_runner',
        output='screen',
        parameters=[{'mode': mode, 'vehicle': arg('vehicle'), 'maneuvers': arg('maneuvers'),
                     'auto_start': flag('auto_start'), 'meta': arg('meta'), 'use_sim_time': sim_time,
                     'coast_topic': arg('coast_topic')}])
    estimator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('unicorn_state_estimation'), 'launch', 'state_estimator.launch.py')),
        launch_arguments={'vehicle': arg('vehicle'), 'use_sim_time': arg('use_sim_time')}.items())
    actions = [estimator, runner,
               RegisterEventHandler(OnProcessExit(target_action=runner, on_exit=[Shutdown(reason='maneuvers finished')]))]
    if arg('bag'):
        actions.append(ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-s', 'mcap', '-o', arg('bag'), *TOPICS], output='screen'))
    return actions


def generate_launch_description():
    share = get_package_share_directory('unicorn_identification')
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='car', description='car | sim'),
        DeclareLaunchArgument('vehicle', default_value='CAR', description='priors: config/<vehicle>'),
        DeclareLaunchArgument('maneuvers', default_value=os.path.join(share, 'config', 'maneuvers.yaml')),
        DeclareLaunchArgument('auto_start', default_value='false', description='start when the estimate has been fresh for 3 s'),
        DeclareLaunchArgument('bag', default_value='', description='output folder of the recording; empty = no recording'),
        DeclareLaunchArgument('meta', default_value='{}', description='json written to /ident/meta'),
        DeclareLaunchArgument('coast_topic', default_value='', description='std_msgs/Bool that releases the motor (sim only)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=_nodes),
    ])
