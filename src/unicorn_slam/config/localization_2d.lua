-- Cartographer 2D pure localization on a saved .pbstream (GL-5 /scan + MicroStrain IMU).
-- Ported from unicorn_ws_backup stack_master/config/localization_2d.lua (2026-11-06).
-- Changes: tracking_frame base_link -> imu_link (required when use_imu_data = true);
-- 2026-11-21: own TF tree so it can run next to KISS-ICP (which owns map -> base_link):
-- no TF from Cartographer; carto_tf_bridge turns /tracked_pose into carto_map -> carto_base_link,
-- and the launch adds the static map -> carto_map from maps/<map>/carto_to_glim.yaml (align_maps).
include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "carto_map",
  tracking_frame = "imu_link_upright",  -- imu_link position, base_link orientation (carto_tf_bridge);
                                        -- imu_link itself is upside down -> ambiguous gravity alignment
  published_frame = "base_link",
  odom_frame = "carto_odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = false,  -- true flips base_link: imu_link is mounted upside down (2026-11-21) and the 2D projection is applied to the tracking frame
  publish_to_tf = false,            -- carto_tf_bridge publishes carto_map -> carto_base_link
  publish_tracked_pose = true,
  use_pose_extrapolator = true,
  use_odometry = false,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 10,   -- increase when the lidar is slow and the car is fast
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 1e-2,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.num_background_threads = 6

TRAJECTORY_BUILDER_2D.min_range = 0.12
TRAJECTORY_BUILDER_2D.max_range = 10.
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 3.
TRAJECTORY_BUILDER_2D.use_imu_data = true
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(0.1)
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 0.1
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 10

POSE_GRAPH.constraint_builder.min_score = 0.60
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.80
TRAJECTORY_BUILDER.pure_localization_trimmer = {
  max_submaps_to_keep = 3,
}
POSE_GRAPH.optimize_every_n_nodes = 3
POSE_GRAPH.global_sampling_ratio = 0.003
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 3.
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.angular_search_window = math.rad(30.)

return options
