std_msgs/Header header        # frame_id map
string child_frame_id         # base_link

# pose of base_link (rear axle, ground) in map
float64 x
float64 y
float64 yaw

# velocity of the CENTRE OF GRAVITY in the body frame
float64 v_x                   # [m/s] forward
float64 v_y                   # [m/s] left
float64 yaw_rate              # [rad/s]
float64 beta                  # [rad] sideslip at the CoG, atan2(v_y, |v_x|)

float64 steering_angle        # [rad] actual road-wheel angle
float64 wheel_speed           # [m/s] rear wheel surface speed
float64 dynamic_weight

# per axle; forces in the WHEEL frame, whole axle
float64 slip_angle_front      # [rad]
float64 slip_angle_rear
float64 slip_ratio_front
float64 slip_ratio_rear
float64 fx_front              # [N]
float64 fx_rear
float64 fy_front
float64 fy_rear
float64 fz_front              # [N] analytic load (static + longitudinal transfer)
float64 fz_rear

# tyre force sum in the body frame divided by mass
float64 a_x                   # [m/s^2]
float64 a_y
float64 yaw_accel             # [rad/s^2] yaw moment of the tyres / yaw inertia
