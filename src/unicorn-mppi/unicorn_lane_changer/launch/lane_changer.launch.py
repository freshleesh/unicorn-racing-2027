"""Lane changer: ros2 launch unicorn_lane_changer lane_changer.launch.py map:=map_1127_1959

The controller follows it when started with reference_topic:=/lane_changer/reference (mppi.launch.py).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map folder with raceline/lanes (made by make_lanes)'),
        DeclareLaunchArgument('maps_root', default_value='', description='empty: $UNICORN_WS/maps'),
        DeclareLaunchArgument('odom_topic', default_value='/state_estimator/odom'),
        DeclareLaunchArgument('speed_scale', default_value='1.0', description='that of the controller'),
        DeclareLaunchArgument('avoid', default_value='false', description='MPPI has its own obstacle avoidance'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='unicorn_lane_changer', executable='lane_changer', name='lane_changer', output='screen',
             parameters=[{
                 'map': LaunchConfiguration('map'),
                 'maps_root': LaunchConfiguration('maps_root'),
                 'speed_scale': ParameterValue(LaunchConfiguration('speed_scale'), value_type=float),
                 'avoid': ParameterValue(LaunchConfiguration('avoid'), value_type=bool),
                 'odom_topic': LaunchConfiguration('odom_topic'),
                 'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}]),
    ])
