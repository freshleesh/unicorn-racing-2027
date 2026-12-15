"""Gazebo simulator on the team interfaces: the car, a world built from a team map, and the VESC / cmd_gate chain.

    source unicorn.sh && source src/sim-gazebo/sim_env.sh
    ros2 launch unicorn_gz_bringup bringup.launch.py map:=map_1127_1959

Publishes /scan, /microstrain/imu/data, /vesc/sensors/core, /vesc/odom, /clock, /sim/odom_truth, /sim/gt_state and
(localization:=emulator) /locest/odometry with TF map -> base_link. Commands go to /drive (team cmd_gate).
"""
import atexit
import glob
import os
import re
import subprocess
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetParameter

MODEL_ARGS = ('mu_scale', 'mass_scale', 'cornering_scale_front', 'cornering_scale_rear', 'actuator_lag_scale',
              'steer_delay', 'grip_scale', 'command_delay', 'lidar_noise_stddev', 'imu_noise_scale', 'sensor_seed')


def _run(command):
    done = subprocess.run(command, capture_output=True, text=True)
    if done.returncode != 0:
        raise RuntimeError(f'{" ".join(command)}\n{done.stderr[-2000:]}')
    return done.stdout.strip()


def _gz_env():
    """The gz launcher loads the system libprotobuf next to the conda gz libraries and crashes in transport discovery; preload the matching one."""
    prefix = os.environ.get('CONDA_PREFIX', '')
    found = sorted(glob.glob(os.path.join(prefix, 'lib', 'libprotobuf.so.*'))) if prefix else []
    return {'LD_PRELOAD': found[0]} if found else {}


def _remote_view(ws):
    """The team bridge, unchanged, from the simulator domain 67 to domain 68 on WiFi; only this process gets the WiFi DDS config."""
    domain = os.environ.get('ROS_DOMAIN_ID')
    if domain != '67':
        raise RuntimeError(f'remote_view needs the simulator domain: source src/sim-gazebo/sim_env.sh (ROS_DOMAIN_ID={domain})')
    config = os.path.join(ws, 'src', 'sim-gazebo', 'cyclonedds_sim_remote.xml')
    return ExecuteProcess(
        cmd=[sys.executable, os.path.join(ws, 'tools', 'unicorn_bridge.py'), '--car', '67', '--wifi', '68'],
        additional_env={'CYCLONEDDS_URI': f'file://{config}'}, name='sim_remote_bridge', output='screen')


def _detector(ws, name, localization, margin, confirm):
    """The team obstacle_node as /obstacles, or None where it cannot detect anything; team obstacles.launch.py has no use_sim_time."""
    curves = os.path.join(ws, 'maps', name, 'locest', 'curves.npz')
    reason = None
    if localization == 'none':
        reason = 'localization:=none publishes no /locest/odometry'
    elif not os.path.isfile(curves):
        reason = f'{curves} is missing'
    if reason:
        get_logger('bringup').warning(f'obstacle detection is not started: {reason}. MPPI will not see obstacles.')
        return None
    return Node(package='locest_ros', executable='obstacle_node', name='obstacles', output='screen',
                parameters=[{'map': name, 'maps_root': os.path.join(ws, 'maps'), 'use_sim_time': True,
                             'margin': float(margin), 'confirm': int(confirm)}])


def _setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    flag = lambda name: arg(name).lower() in ('1', 'true')  # noqa: E731
    ws = os.environ.get('UNICORN_WS')
    if not ws:
        raise RuntimeError('UNICORN_WS is not set: source unicorn.sh')
    sys.path.insert(0, os.path.join(get_package_prefix('unicorn_gz_bringup'), 'lib', 'unicorn_gz_bringup'))
    import sim_common
    atexit.register(sim_common.reap_descendants)

    name = arg('map')
    lib = lambda pkg, script: os.path.join(get_package_prefix(pkg), 'lib', pkg, script)  # noqa: E731
    world = arg('world')
    if world == 'auto':
        command = [lib('unicorn_gz_worlds', 'map_to_world.py'),
                   os.path.join(ws, 'maps', name, 'grid', f'{name}.yaml'),
                   '--base-world', os.path.join(get_package_share_directory('unicorn_gz_worlds'), 'worlds', 'sensors_1ms.sdf'),
                   '--downsample', arg('wall_collision_downsample')]
        curves = os.path.join(ws, 'maps', name, 'locest', 'curves.npz')
        walls = arg('walls')
        if walls == 'auto':
            walls = 'curves' if arg('localization') == 'locest' and os.path.isfile(curves) else 'grid'
        if walls == 'curves':
            command += ['--curves', curves]
        elif walls != 'grid':
            raise RuntimeError(f'walls:={walls} (auto | grid | curves)')
        world = _run(command)
    world_name = re.search(r'<world\s+name="([^"]+)"', open(world).read()).group(1)

    raceline = sim_common.load_raceline(name)
    x, y, yaw = sim_common.spawn_pose(raceline, float(arg('start_s')), float(arg('start_d')))
    x = float(arg('spawn_x')) if arg('spawn_x') != 'auto' else x
    y = float(arg('spawn_y')) if arg('spawn_y') != 'auto' else y
    yaw = float(arg('spawn_yaw')) if arg('spawn_yaw') != 'auto' else yaw

    model = [lib('unicorn_gz_description', 'gen_model.py'), f'--vehicle={arg("vehicle")}',
             f'--surface={arg("surface")}', f'--perturbation={arg("perturbation")}']
    model += [f'{key}:={arg(key)}' for key in MODEL_ARGS]
    model_sdf = _run(model)

    unicorn = get_package_share_directory('unicorn_bringup')
    cfg = os.path.join(unicorn, 'config')
    vesc_yaml = os.path.join(cfg, 'vesc.yaml')
    gui = flag('gzgui')
    gz = ExecuteProcess(cmd=['gz', 'sim', '-r', '-v', '1', *([] if gui else ['-s']), world, '--force-version', '8'],
                        additional_env=_gz_env(), output='screen')
    nodes = [
        SetParameter(name='use_sim_time', value=True),
        SetEnvironmentVariable('UNICORN_GZ_RTF_WATCHDOG', arg('rtf_watchdog')),
        gz,
        Node(package='ros_gz_sim', executable='create', name='spawn_unicorn_f110', output='screen',
             arguments=['-file', model_sdf, '-name', 'unicorn_f110', '-x', str(x), '-y', str(y), '-z', '0.0', '-Y', str(yaw)]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='unicorn_gz_bridge', output='screen',
             parameters=[{'config_file': os.path.join(get_package_share_directory('unicorn_gz_bringup'), 'config', 'bridge.yaml')}]),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'yaml_filename': os.path.join(ws, 'maps', name, 'grid', f'{name}.yaml')}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_map', output='screen',
             parameters=[{'autostart': True, 'node_names': ['map_server']}]),
        GroupAction([
            PushRosNamespace('vesc'),
            Node(package='vesc_ackermann', executable='ackermann_to_vesc_node', name='ackermann_to_vesc_node',
                 output='screen', parameters=[vesc_yaml]),
            Node(package='vesc_ackermann', executable='vesc_to_odom_node', name='vesc_to_odom_node',
                 output='screen', parameters=[vesc_yaml]),
        ]),
        Node(package='unicorn_bringup', executable='cmd_gate', name='cmd_gate', output='screen',
             parameters=[os.path.join(cfg, 'cmd_gate.yaml')]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(unicorn, 'launch', 'low_level.launch.py')),
            launch_arguments={'use_vesc': 'false', 'use_gl5': 'false', 'use_mid360': 'false',
                              'use_microstrain': 'false'}.items()),
        Node(package='unicorn_gz_bringup', executable='relocate.py', name='relocate', output='screen'),
        Node(package='unicorn_gz_bringup', executable='sim_markers.py', name='sim_markers', output='screen',
             parameters=[{'map': name, 'vehicle': arg('vehicle')}]),
    ]
    localization = arg('localization')
    if localization == 'emulator':
        nodes.append(Node(package='unicorn_gz_bringup', executable='localization_emulator.py', name='localization_emulator',
                          output='screen', parameters=[{'preset': arg('preset'), 'seed': int(arg('seed')),
                                     'jumps': arg('jumps'), 'dropouts': arg('dropouts')}]))
    elif localization == 'locest':
        nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('locest_ros'), 'launch', 'locest.launch.py')),
            launch_arguments={'map': name, 'maps_root': os.path.join(ws, 'maps'), 'child_frame': 'base_link',
                              'init_from': '/sim/odom_truth'}.items()))
    elif localization != 'none':
        raise RuntimeError(f'localization:={localization} (emulator | locest | none)')
    nodes.append(Node(package='unicorn_gz_bringup', executable='sim_obstacles.py', name='sim_obstacles', output='screen',
                      parameters=[{'world': world_name, 'map': name, 'obstacles_yaml': arg('obstacles'),
                                   'diameter': float(arg('obstacle_diameter')), 'height': float(arg('obstacle_height'))}]))
    if flag('detect'):
        detector = _detector(ws, name, localization, arg('detect_margin'), arg('detect_confirm'))
        if detector:
            nodes.append(detector)
    if flag('remote_view'):
        nodes.append(_remote_view(ws))
    if flag('rviz'):
        nodes.append(ExecuteProcess(
            cmd=['rviz2', '-d', os.path.join(get_package_share_directory('unicorn_gz_bringup'), 'rviz', 'sim.rviz')],
            output='log'))
    return nodes


def generate_launch_description():
    declare = lambda name, default, doc='': DeclareLaunchArgument(name, default_value=default, description=doc)  # noqa: E731
    return LaunchDescription([
        declare('map', 'map_1127_1959', 'folder in $UNICORN_WS/maps (grid/<map>.yaml and raceline/raceline.csv)'),
        declare('world', 'auto', 'auto: walls from the map (cached in ~/.cache/unicorn_gz); or the path of a world sdf'),
        declare('walls', 'auto', 'grid: walls from the map image; curves: from the locest curve map (the surfaces locest matches against); auto: curves with localization:=locest, else grid'),
        declare('wall_collision_downsample', '2', 'NxN pooling of the wall collision boxes (the lidar sees the full-resolution mesh)'),
        declare('obstacles', '', 'yaml of obstacles (cylinder: diameter, box: size), see config/obstacles_example.yaml'),
        declare('detect', 'true', 'start the team obstacle_node; MPPI only sees what it detects (/obstacles/poses)'),
        declare('detect_margin', '0.30', '[m] obstacle_node margin: points closer than this to a track boundary curve are taken as wall'),
        declare('detect_confirm', '3', 'obstacle_node confirm: scans before a cluster counts as an obstacle'),
        declare('obstacle_diameter', '0.30', '[m] diameter of cylinders added with the RViz Publish Point tool; ros2 param set /sim_obstacles diameter changes it'),
        declare('obstacle_height', '0.50', '[m] height of those cylinders; the lidar plane is 0.14 m above the ground'),
        declare('gzgui', 'false', 'Gazebo GUI; together with RViz it lowers the real-time factor a lot'),
        declare('rviz', 'false', 'start RViz with rviz/sim.rviz'),
        declare('remote_view', 'false', 'relay the simulator topics to domain 68 on WiFi for RViz on a laptop (see laptop_view.sh)'),
        declare('vehicle', 'SIM', 'folder under src/unicorn-mppi/config: the simulated car'),
        declare('surface', 'default', 'tyre file tires/<surface>.yaml'),
        declare('localization', 'emulator', 'emulator: error model on /locest/odometry | locest: the real locest | none'),
        declare('preset', 'moderate', 'emulator error: none | moderate | bad'),
        declare('seed', '3', 'emulator and sensor noise seed'),
        declare('jumps', '', 'emulator pose jumps: run_s:dx:dy[:dyaw_rad[:duration_s]],... (run_s counts from the first motion; duration 0 stays)'),
        declare('dropouts', '', 'emulator pose dropouts: run_s:length_s,...'),
        declare('start_s', '0.0', 'start position along the raceline [m]'),
        declare('start_d', '0.0', 'start offset left of the raceline [m]'),
        declare('spawn_x', 'auto'), declare('spawn_y', 'auto'), declare('spawn_yaw', 'auto'),
        declare('perturbation', '', 'yaml of model perturbations, see config/perturbations/'),
        *[declare(key, '') for key in MODEL_ARGS if key != 'command_delay'],
        declare('command_delay', '0.01', '[s] link delay behind the cmd_gate tick; with the gate hold (about 10 ms) it matches MPPI apply_delay 0.02'),
        declare('rtf_watchdog', 'true', 'the plugin reports the real-time factor every 30 s'),
        OpaqueFunction(function=_setup),
    ])
