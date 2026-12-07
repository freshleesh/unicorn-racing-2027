"""Online grip and cornering-stiffness estimate -> /friction_estimator/scales."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _node(context):
    overrides = LaunchConfiguration('overrides').perform(context)
    values = {'vehicle': LaunchConfiguration('vehicle'), 'surface': LaunchConfiguration('surface'),
              'apply_delay': ParameterValue(LaunchConfiguration('apply_delay'), value_type=float),
              'odom_topic': LaunchConfiguration('odom_topic'),
              'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return [Node(package='unicorn_friction_estimation', executable='friction_estimator_node', name='friction_estimator',
                 output='screen', parameters=([overrides] if overrides else []) + [values])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('vehicle', default_value='CAR'),
        DeclareLaunchArgument('surface', default_value='default'),
        DeclareLaunchArgument('apply_delay', default_value='0.0'),
        DeclareLaunchArgument('odom_topic', default_value='/state_estimator/odom'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('overrides', default_value='', description='params file with stack-specific topics'),
        OpaqueFunction(function=_node),
    ])
