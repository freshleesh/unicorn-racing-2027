"""Lane changer as a Planning block of freshleesh/ur-racestack.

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
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map folder with raceline/lanes (made by make_lanes)'),
        DeclareLaunchArgument('maps_root', description='folder of map folders'),
        DeclareLaunchArgument('steering_use', default_value='1.2', description='share of 0.38 rad planned for turns '
                              'after braking and swerves; the car has 0.45 rad, which is 1.2'),
        Node(package='unicorn_lane_changer', executable='lane_changer', name='lane_changer', output='screen',
             on_exit=Shutdown(),
             parameters=[{'map': ParameterValue(LaunchConfiguration('map'), value_type=str),
                          'maps_root': LaunchConfiguration('maps_root'), 'odom_topic': '/car_state/odom',
                          'path_topic': '/behavior_strategy', 'avoid': True,
                          # the points, not /obstacle_map/obstacles: its circles around long objects block free lanes
                          'obstacle_cloud_topics': ['/obstacle_map/static', '/obstacle_map/dynamic'],
                          'kept_cloud_topic': '/obstacle_map/static', 'visible_topic': '/obstacle_map/obstacles',
                          'own_messages': False,        # the board's recorder does not have them
                          'avoidance.horizon': 8.0,
                          'transition.steering_use': ParameterValue(LaunchConfiguration('steering_use'),
                                                                    value_type=float)}]),
    ])
