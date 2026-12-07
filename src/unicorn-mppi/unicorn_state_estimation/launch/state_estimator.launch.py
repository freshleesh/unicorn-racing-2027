"""State estimator: IMU + wheel + localization pose -> /state_estimator/odom (CoG-referenced EKF, base_link output)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _node(context):
    config = os.path.join(get_package_share_directory('unicorn_state_estimation'), 'config', 'state_estimator.yaml')
    overrides = LaunchConfiguration('overrides').perform(context)
    values = {
        'vehicle': LaunchConfiguration('vehicle'),
        'surface': LaunchConfiguration('surface'),
        'command.apply_delay': ParameterValue(LaunchConfiguration('apply_delay'), value_type=float),
        'filter.use_tyre_model': ParameterValue(LaunchConfiguration('use_tyre_model'), value_type=bool),
        'output.topic': LaunchConfiguration('output_topic'),
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return [Node(package='unicorn_state_estimation', executable='state_estimator', name='state_estimator',
                 output='screen', parameters=[config] + ([overrides] if overrides else []) + [values])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('vehicle', default_value='CAR', description='folder under src/unicorn-mppi/config'),
        DeclareLaunchArgument('surface', default_value='default'),
        DeclareLaunchArgument('apply_delay', default_value='0.0'),
        DeclareLaunchArgument('use_tyre_model', default_value='false'),
        DeclareLaunchArgument('output_topic', default_value='/state_estimator/odom'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('overrides', default_value='', description='params file with stack-specific topics'),
        OpaqueFunction(function=_node),
    ])
