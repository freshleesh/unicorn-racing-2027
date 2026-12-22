"""Lane changer as a Planning block of freshleesh/ur-racestack: obstacle adapter and lane changer.

    ros2 launch unicorn_lane_changer racestack.launch.py map:=map_1215_1631 maps_root:=/work/unicorn-rs/cars/nuc14/maps

Publishes the path on /behavior_strategy, like the stack's other planners; its Controller block drives it.
Needs the localization (/car_state/odom), the Obstacle map module and maps/<map>/raceline/lanes.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    circles = '/lane_changer/obstacles'
    # all or nothing: a lane changer without obstacles would plan straight through them
    common = {'output': 'screen', 'on_exit': Shutdown()}
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map folder with raceline/lanes (made by make_lanes)'),
        DeclareLaunchArgument('maps_root', description='folder of map folders'),
        DeclareLaunchArgument('steering_use', default_value='1.2', description='share of 0.38 rad planned for turns '
                              'after braking and swerves; the car has 0.45 rad, which is 1.2'),
        Node(package='unicorn_obstacle_adapter', executable='obstacle_adapter', name='lane_obstacle_adapter',
             parameters=[{'output_topic': circles}], **common),
        Node(package='unicorn_lane_changer', executable='lane_changer', name='lane_changer',
             parameters=[{'map': ParameterValue(LaunchConfiguration('map'), value_type=str),
                          'maps_root': LaunchConfiguration('maps_root'), 'odom_topic': '/car_state/odom',
                          'path_topic': '/behavior_strategy', 'avoid': True, 'obstacle_circles_topic': circles,
                          'obstacle_surface_offset': 0.0,
                          'transition.steering_use': ParameterValue(LaunchConfiguration('steering_use'),
                                                                    value_type=float)}], **common),
    ])
