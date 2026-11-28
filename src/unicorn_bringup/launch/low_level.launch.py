"""UNICORN low level: sensors + VESC + static TF + command gate.

    ros2 launch unicorn_bringup low_level.launch.py
    ros2 launch unicorn_bringup low_level.launch.py use_mid360:=true   (Mid-360 off by default since 2026-11-27)

Topics
  /drive                      AckermannDriveStamped  <- send commands here
  /vesc/ackermann_cmd         (cmd_gate output, limited + timeout)
  /vesc/odom                  wheel odometry
  /vesc/sensors/core          VESC state
  /vesc/sensors/imu/raw       VESC IMU
  /scan                       SOSLAB GL-5 2D LiDAR (frame gl5_laser)
  /livox/lidar  /livox/imu    Mid-360 3D LiDAR+IMU (frame livox_frame)
  /microstrain/imu/data       MicroStrain IMU      (frame imu_link)
"""
import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch.actions import GroupAction


def _quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def _static_tf_nodes(tf_yaml):
    with open(tf_yaml) as f:
        cfg = yaml.safe_load(f)
    parent = cfg['parent']
    nodes = []
    for child, t in cfg['transforms'].items():
        qx, qy, qz, qw = _quat_from_rpy(t.get('roll', 0.0), t.get('pitch', 0.0), t.get('yaw', 0.0))
        nodes.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            name=f'tf_{parent}_to_{child}', output='log',
            arguments=['--x', str(t.get('x', 0.0)), '--y', str(t.get('y', 0.0)), '--z', str(t.get('z', 0.0)),
                       '--qx', str(qx), '--qy', str(qy), '--qz', str(qz), '--qw', str(qw),
                       '--frame-id', parent, '--child-frame-id', child]))
    return nodes


def generate_launch_description():
    share = get_package_share_directory('unicorn_bringup')
    cfg = os.path.join(share, 'config')

    args = [
        DeclareLaunchArgument('use_vesc', default_value='true', description='VESC driver + ackermann + odom + cmd_gate'),
        DeclareLaunchArgument('use_gl5', default_value='true', description='SOSLAB GL-5 2D LiDAR -> /scan'),
        DeclareLaunchArgument('use_mid360', default_value='false',  # Mid-360 removed from the car 2026-11-27 (nuc14)
                               description='Livox Mid-360 -> /livox/lidar, /livox/imu'),
        DeclareLaunchArgument('use_microstrain', default_value='true', description='MicroStrain IMU -> /microstrain/imu/data'),
    ]

    vesc_yaml = os.path.join(cfg, 'vesc.yaml')
    vesc = GroupAction(condition=IfCondition(LaunchConfiguration('use_vesc')), actions=[
        PushRosNamespace('vesc'),
        Node(package='vesc_driver', executable='vesc_driver_node', name='vesc_driver_node',
             output='screen', parameters=[vesc_yaml]),
        Node(package='vesc_ackermann', executable='ackermann_to_vesc_node', name='ackermann_to_vesc_node',
             output='screen', parameters=[vesc_yaml]),
        Node(package='vesc_ackermann', executable='vesc_to_odom_node', name='vesc_to_odom_node',
             output='screen', parameters=[vesc_yaml]),
    ])
    cmd_gate = Node(package='unicorn_bringup', executable='cmd_gate', name='cmd_gate', output='screen',
                    parameters=[os.path.join(cfg, 'cmd_gate.yaml')],
                    condition=IfCondition(LaunchConfiguration('use_vesc')))

    gl5 = Node(package='soslab_gl5_driver', executable='gl5_node', name='gl5_node', output='screen',
               parameters=[os.path.join(cfg, 'gl5.yaml')],
               condition=IfCondition(LaunchConfiguration('use_gl5')))
    mid360 = Node(package='livox_ros_driver2', executable='livox_ros_driver2_node',
                  name='livox_lidar_publisher', output='screen',
                  condition=IfCondition(LaunchConfiguration('use_mid360')),
                  parameters=[{
                      'xfer_format': 0,          # 0 = PointCloud2 (PointXYZRTLT)
                      'multi_topic': 0,
                      'data_src': 0,
                      'publish_freq': 10.0,
                      'output_data_type': 0,
                      'frame_id': 'livox_frame',
                      'lvx_file_path': '',
                      'user_config_path': os.path.join(cfg, 'mid360.json'),
                      'cmdline_input_bd_code': 'livox0000000001',
                  }])

    ms_share = get_package_share_directory('microstrain_inertial_driver')
    with open(os.path.join(ms_share, 'microstrain_inertial_driver_common', 'config', 'params.yml')) as f:
        ms_defaults = yaml.safe_load(f)
    microstrain = Node(package='microstrain_inertial_driver', executable='microstrain_inertial_driver_node',
                       name='microstrain_inertial_driver', namespace='microstrain', output='screen',
                       condition=IfCondition(LaunchConfiguration('use_microstrain')),
                       parameters=[ms_defaults, os.path.join(cfg, 'microstrain.yaml')])

    return LaunchDescription(args + [vesc, cmd_gate, gl5, mid360, microstrain]
                             + _static_tf_nodes(os.path.join(cfg, 'sensors_tf.yaml')))
