"""ros2 launch unicorn_speed_fit speed_fit.launch.py map:=map_1127_1959 [maps_root:=<folder of maps>]"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    text = lambda name: ParameterValue(LaunchConfiguration(name), value_type=str)  # noqa: E731
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map folder with raceline/ and, if there are any, raceline/lanes'),
        DeclareLaunchArgument('maps_root', default_value='', description='empty: $UNICORN_WS/maps'),
        DeclareLaunchArgument('arbiter_topic', default_value='/vesc/arbiter/state', description='empty: none'),
        Node(package='unicorn_speed_fit', executable='speed_fit', name='speed_fit', output='screen',
             on_exit=Shutdown(),
             parameters=[{'map': text('map'), 'maps_root': text('maps_root'),
                          'arbiter_topic': text('arbiter_topic')}]),
    ])
