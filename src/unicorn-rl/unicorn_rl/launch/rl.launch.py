"""RL controller: state estimator (or the simulator's true state, or any odometry topic) + rl_node, output /drive.

    ros2 launch unicorn_rl rl.launch.py map:=map_1127_1959 [policy:=e0_0.33|e0_0.6|<path .pt>] [speed_max:=1.0]
        [record:=~/rl_logs] [explore_sigma:=0.05] [adapter:=false]
        [trim:=off|fixed|online] [trim_file:=~/trims/gazebo.json] [trim_parts:=steer,speed] [trim_save:=<path>]
        [dref_topic:=/behavior_strategy] [dref_timeout:=0.3]

Needs low_level (cmd_gate, VESC, IMU), a localization publishing /locest/odometry, the rl-racing checkout
($RL_RACING or rl_racing_root) and torch in the Python env. See src/unicorn-rl/README.md.
dref_topic: follow a local planner's path around obstacles (astar.launch.py starts ur-racestack's A*; needs ur_msgs).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


#: policy:= when empty — the more accurate of the two exported policies (src/unicorn-rl/policy/README.md)
DEFAULT_POLICY = 'e0_0.33'


def _nodes(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    sim_time = arg('use_sim_time').lower() in ('1', 'true')
    source = arg('state_source')
    topics = {'estimate': '/state_estimator/odom', 'truth': '/sim/odom_truth', 'topic': arg('state_topic')}
    if source not in topics or not topics[source]:
        raise RuntimeError(f'state_source:={source} (estimate | truth | topic with state_topic:=...)')
    params = {'map': arg('map'), 'maps_root': arg('maps_root'), 'policy': arg('policy') or DEFAULT_POLICY,
              'rl_racing_root': arg('rl_racing_root'), 'speed_max': float(arg('speed_max')),
              'state_topic': topics[source], 'use_sim_time': sim_time,
              'record': arg('record'), 'explore_sigma': float(arg('explore_sigma')),
              'adapter': arg('adapter').lower() in ('1', 'true'),
              'trim': arg('trim'), 'trim_file': arg('trim_file'), 'trim_parts': arg('trim_parts'),
              'trim_save': arg('trim_save'),
              'dref_topic': arg('dref_topic'), 'dref_timeout': float(arg('dref_timeout'))}
    overrides = arg('overrides')
    nodes = [Node(package='unicorn_rl', executable='rl_node', name='rl', output='screen',
                  parameters=[arg('params')] + ([overrides] if overrides else []) + [params])]
    if source == 'estimate':
        nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('unicorn_state_estimation'), 'launch', 'state_estimator.launch.py')),
            launch_arguments={'vehicle': arg('vehicle'), 'surface': arg('surface'),
                              'overrides': arg('estimator_overrides') or overrides,
                              'apply_delay': arg('apply_delay'), 'use_sim_time': arg('use_sim_time')}.items()))
    return nodes


def generate_launch_description():
    share = get_package_share_directory('unicorn_rl')
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map folder with raceline/global_waypoints.json'),
        DeclareLaunchArgument('maps_root', default_value='', description='folder of map folders; empty: $UNICORN_WS/maps'),
        DeclareLaunchArgument('policy', default_value=DEFAULT_POLICY,
                              description='name in src/unicorn-rl/policy (e0_0.33, e0_0.6) or a .pt path'),
        DeclareLaunchArgument('rl_racing_root', default_value='', description='rl-racing checkout; empty: $RL_RACING or ~/rl-racing'),
        DeclareLaunchArgument('speed_max', default_value='1.0', description='[m/s] cap on the speed command'),
        DeclareLaunchArgument('record', default_value='', description='folder for run logs (fine-tuning data); empty: off'),
        DeclareLaunchArgument('explore_sigma', default_value='0.0', description='noise on the policy output u while recording'),
        DeclareLaunchArgument('adapter', default_value='true', description='false: a fine-tuned policy without its adapter'),
        DeclareLaunchArgument('trim', default_value='off',
                              description='steering-link / speed-loop correction: off | fixed (trim_file) | online'),
        DeclareLaunchArgument('trim_file', default_value='', description='trim file (estimate_trims.py or trim_save output)'),
        DeclareLaunchArgument('trim_parts', default_value='steer,speed', description='loops the trim corrects'),
        DeclareLaunchArgument('trim_save', default_value='', description='write the trim estimates here (every 30 s, on exit)'),
        DeclareLaunchArgument('dref_topic', default_value='',
                              description='local planner path to follow (ur_msgs/BehaviorStrategy, e.g. /behavior_strategy); '
                                          'empty: the raceline'),
        DeclareLaunchArgument('dref_timeout', default_value='0.3', description='[s] no plan for that long: back to the raceline'),
        DeclareLaunchArgument('state_source', default_value='estimate',
                              description='estimate (state estimator) | truth (simulator) | topic (state_topic)'),
        DeclareLaunchArgument('state_topic', default_value='', description='odometry topic for state_source:=topic'),
        DeclareLaunchArgument('vehicle', default_value='CAR', description='state estimator: src/unicorn-mppi/config/<vehicle>'),
        DeclareLaunchArgument('surface', default_value='default'),
        DeclareLaunchArgument('apply_delay', default_value='0.02', description='[s] state estimator command delay'),
        DeclareLaunchArgument('overrides', default_value='', description='params file applied on top, for every node here'),
        DeclareLaunchArgument('estimator_overrides', default_value='', description='params file for the estimator; empty: overrides'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'rl.yaml')),
        OpaqueFunction(function=_nodes),
    ])
