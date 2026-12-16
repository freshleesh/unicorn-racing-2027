"""RL controller as the Controller block of freshleesh/ur-racestack: state estimator + rl_node.

    ros2 launch unicorn_rl racestack.launch.py map:=map_1127_1959 maps_root:=/work/unicorn-rs/cars/nuc14/maps [policy:=e0_0.6]
        [record:=~/rl_logs] [trim:=off|fixed|online] [trim_file:=...] [trim_parts:=steer,speed] [trim_save:=...]
        [dref_topic:=/behavior_strategy]   (follow the A* / state machine local path around obstacles)

Needs the stack's sensors, static TF, localization (/car_state/odom) and drive gate; UNICORN_WS points at this
repository. The estimator reads unicorn_mppi/config/racestack.yaml (the same topics as for MPPI).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('unicorn_rl')
    passed = ('map', 'maps_root', 'policy', 'rl_racing_root', 'speed_max', 'vehicle', 'overrides', 'estimator_overrides',
              'record', 'trim', 'trim_file', 'trim_parts', 'trim_save', 'dref_topic', 'dref_timeout')
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map folder with raceline/global_waypoints.json'),
        DeclareLaunchArgument('maps_root', description='folder of map folders'),
        DeclareLaunchArgument('policy', default_value='', description='e0_0.33 | e0_0.6 | .pt path; empty: rl.launch.py default'),
        DeclareLaunchArgument('rl_racing_root', default_value=''),
        DeclareLaunchArgument('speed_max', default_value='1.0',
                              description='[m/s] the drive gate\'s max_auto_speed, so the command is what the gate passes'),
        DeclareLaunchArgument('vehicle', default_value='CAR'),
        DeclareLaunchArgument('record', default_value='', description='folder for run logs; empty: off'),
        DeclareLaunchArgument('trim', default_value='off', description='off | fixed (trim_file) | online'),
        DeclareLaunchArgument('trim_file', default_value=''),
        DeclareLaunchArgument('trim_parts', default_value='steer,speed'),
        DeclareLaunchArgument('trim_save', default_value=''),
        DeclareLaunchArgument('dref_topic', default_value='', description='/behavior_strategy: follow its local_wpnts'),
        DeclareLaunchArgument('dref_timeout', default_value='0.3'),
        DeclareLaunchArgument('overrides', default_value=os.path.join(share, 'config', 'racestack.yaml')),
        DeclareLaunchArgument('estimator_overrides', default_value=os.path.join(
            get_package_share_directory('unicorn_mppi'), 'config', 'racestack.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'rl.launch.py')),
            launch_arguments={name: LaunchConfiguration(name) for name in passed}.items()),
    ])
