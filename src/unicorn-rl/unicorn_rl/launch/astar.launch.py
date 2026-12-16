"""The team's A* local planner (freshleesh/ur-racestack, nuc14) next to this stack, for the RL controller's dref_topic.

    ros2 launch unicorn_rl astar.launch.py map:=map_1127_1959 [odom_topic:=/sim/odom_truth] [input:=obstacle_map|scan]
        [ur_racestack:=~/ur-racestack] [astar_args:="-p a_brake:=3.2 -p stop_margin:=0.45"]

Starts:
  global_waypoints  this map's raceline as racestack's /global_waypoints (ur_msgs/WpntArray, every 2 s)
  obstacle_map      lidar points that are not the map's walls (/scan, /map, TF map -> lidar), input:=obstacle_map only
  astar_planner     /behavior_strategy (local_wpnts from the car on, state ASTAR / ASTAR_BLOCKED), /astar/state,
                    /astar/path, /astar/costmap
The two planners are the Rust binaries built by src/unicorn-rl/astar/build_astar.sh in <ur_racestack>/ros/target/release;
every terminal needs `source <ur_racestack>/ros/.msgs_unicorn/install/local_setup.bash` (ur_msgs) after unicorn.sh.
They run on wall time (no use_sim_time): they use the scan stamps only for TF, and the RL node times plans by their
arrival, so they work with Gazebo's sim-time sensors.

Then: ros2 launch unicorn_rl rl.launch.py ... dref_topic:=/behavior_strategy (src/unicorn-rl/README.md).
"""
import os
import shlex

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _ur_racestack(path: str) -> str:
    return os.path.abspath(os.path.expanduser(path or os.environ.get('UR_RACESTACK', '') or '~/ur-racestack'))


def _nodes(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    ur = _ur_racestack(arg('ur_racestack'))
    release = os.path.join(ur, 'ros', 'target', 'release')
    for exe in ('astar_planner', 'obstacle_map'):
        if not os.access(os.path.join(release, exe), os.X_OK):
            raise RuntimeError(f'{release}/{exe} not found: run src/unicorn-rl/astar/build_astar.sh {ur} '
                               '(or pass ur_racestack:=<checkout>)')
    try:
        get_package_prefix('ur_msgs')
    except PackageNotFoundError as e:
        raise RuntimeError(f'ur_msgs is not in this environment: source {ur}/ros/.msgs_unicorn/install/local_setup.bash '
                           '(built by src/unicorn-rl/astar/build_astar.sh)') from e
    source = arg('input')
    if source not in ('obstacle_map', 'scan'):
        raise RuntimeError(f'input:={source} (obstacle_map | scan)')
    odom = arg('odom_topic')
    nodes = [Node(package='unicorn_rl', executable='global_waypoints', name='global_waypoints', output='screen',
                  parameters=[{'map': arg('map'), 'maps_root': arg('maps_root')}])]
    if source == 'obstacle_map':
        nodes.append(ExecuteProcess(
            cmd=[os.path.join(release, 'obstacle_map'), '--ros-args', '-p', f'odom_topic:={odom}',
                 *shlex.split(arg('obstacle_map_args'))],
            name='obstacle_map', output='screen'))
    nodes.append(ExecuteProcess(
        cmd=[os.path.join(release, 'astar_planner'), '--ros-args', '-p', f'odom_topic:={odom}', '-p', f'input:={source}',
             *shlex.split(arg('astar_args'))],
        name='astar_planner', output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map folder with raceline/global_waypoints.json'),
        DeclareLaunchArgument('maps_root', default_value='', description='folder of map folders; empty: $UNICORN_WS/maps'),
        DeclareLaunchArgument('ur_racestack', default_value='',
                              description='ur-racestack checkout with the built planners; '
                                          'empty: $UR_RACESTACK or ~/ur-racestack'),
        DeclareLaunchArgument('odom_topic', default_value='/sim/odom_truth',
                              description='car pose in the map frame + speed (Gazebo: /sim/odom_truth; car: the localization)'),
        DeclareLaunchArgument('input', default_value='obstacle_map',
                              description='obstacle_map: obstacles from the obstacle map | '
                                          'scan: the raw scan with the planner\'s memory'),
        DeclareLaunchArgument('astar_args', default_value='',
                              description='more --ros-args for astar_planner, e.g. "-p a_brake:=3.2"'),
        DeclareLaunchArgument('obstacle_map_args', default_value='', description='more --ros-args for obstacle_map'),
        OpaqueFunction(function=_nodes),
    ])
