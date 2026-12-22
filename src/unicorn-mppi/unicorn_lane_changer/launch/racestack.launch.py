"""Lane changer as a Controller block of freshleesh/ur-racestack: obstacle adapter, lane changer and ff controller.

    ros2 launch unicorn_lane_changer racestack.launch.py map:=map_1215_1631 maps_root:=/work/unicorn-rs/cars/nuc14/maps

Needs the stack's localization (/car_state/odom), Obstacle map module and drive gate, and maps/<map>/raceline/lanes.
The ff controller is the Python one of the stack's unicorn_control with its own parameters.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def number(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)
    config = os.path.join(get_package_share_directory('unicorn_control'), 'config', 'ff_controller.yaml')
    circles = '/lane_changer/obstacles'
    # all or nothing: without the lane changer the controller would drive the raceline and avoid nothing
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map folder with raceline/lanes (made by make_lanes)'),
        DeclareLaunchArgument('maps_root', description='folder of map folders'),
        DeclareLaunchArgument('speed_scale', default_value='0.3', description='x line speed'),
        DeclareLaunchArgument('speed_max', default_value='1.0', description='[m/s] the drive gate\'s max_auto_speed'),
        DeclareLaunchArgument('steering_use', default_value='1.2', description='share of 0.38 rad planned for turns '
                              'after braking and swerves; the car has 0.45 rad, which is 1.2'),
        Node(package='unicorn_obstacle_adapter', executable='obstacle_adapter', name='lane_obstacle_adapter',
             output='screen', on_exit=Shutdown(), parameters=[{'output_topic': circles}]),
        Node(package='unicorn_lane_changer', executable='lane_changer', name='lane_changer', output='screen', on_exit=Shutdown(),
             parameters=[{'map': ParameterValue(LaunchConfiguration('map'), value_type=str),
                          'maps_root': LaunchConfiguration('maps_root'), 'odom_topic': '/car_state/odom',
                          'speed_scale': number('speed_scale'), 'avoid': True, 'obstacle_circles_topic': circles,
                          'obstacle_surface_offset': 0.0, 'transition.steering_use': number('steering_use')}]),
        Node(package='unicorn_lane_changer', executable='ff_lane_controller', name='ff_controller', output='screen', on_exit=Shutdown(),
             parameters=[config, {
                 'raceline': PathJoinSubstitution([LaunchConfiguration('maps_root'), LaunchConfiguration('map'),
                                                   'raceline', 'raceline.csv']),
                 'pose_topic': '/car_state/odom', 'imu_topic': '/imu/data', 'path_topic': '',
                 'drive_topic': '/vesc/high_level/ackermann_cmd', 'speed_scale': number('speed_scale'),
                 'v_max': number('speed_max')}]),
    ])
