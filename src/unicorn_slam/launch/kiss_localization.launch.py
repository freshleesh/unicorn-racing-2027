"""KISS-ICP 3D localization on a GLIM map.

    ros2 launch unicorn_slam kiss_localization.launch.py map:=map_1109_1849

Needs low_level running (/livox/lidar, /livox/imu, /vesc/odom, static TFs).
Map: ~/unicorn_ws/maps/<map>/glim/<map>.pcd, plus the GLIM 2D grid <map>.yaml on /map.
Start: hold the car still ~1 s (gyro bias). If the car is not where the mapping bag
started (GLIM map origin), set its pose with RViz "2D Pose Estimate".
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    name = LaunchConfiguration("map").perform(context)
    root = os.path.expanduser(LaunchConfiguration("maps_root").perform(context))
    d = os.path.join(root, name, "glim")
    pcd = os.path.join(d, name + ".pcd")
    grid = os.path.join(d, name + ".yaml")
    if not os.path.isfile(pcd):
        raise RuntimeError("GLIM map not found: " + pcd)
    cfg = os.path.join(get_package_share_directory("unicorn_slam"), "config", "kiss_localization.yaml")
    nodes = [
        Node(package="kiss_icp_localization", executable="localization_node",
             name="kiss_icp_localization", output="screen",
             parameters=[cfg, {"map_pcd_3d": pcd}]),
    ]
    if os.path.isfile(grid):
        nodes.append(Node(package="nav2_map_server", executable="map_server", name="glim_map_server",
                          output="screen", parameters=[{"yaml_filename": grid, "topic_name": "map",
                                                        "frame_id": "map"}]))
        nodes.append(Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                          name="glim_map_lifecycle", output="screen",
                          parameters=[{"autostart": True, "node_names": ["glim_map_server"]}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable("OMP_NUM_THREADS", os.environ.get("OMP_NUM_THREADS", "8")),
        DeclareLaunchArgument("map", default_value="map_1109_1849"),
        DeclareLaunchArgument("maps_root", default_value="~/unicorn_ws/maps"),
        OpaqueFunction(function=_nodes),
    ])
