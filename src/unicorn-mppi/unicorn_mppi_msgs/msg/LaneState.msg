std_msgs/Header header
string state         # GB_TRACK, TRANSITION, LANE_<n>, RECOVERY
bool position_valid  # false: no fresh odometry; s, d, error are 0 and current_lane is the last one
uint8 current_lane   # lane the car is closest to, 1 = leftmost; also set on the global raceline
uint8 target_line    # 0 = global raceline, 1.. = lane
float32 s            # [m] along the global raceline
float32 d            # [m] offset from it, + left
float32 error        # [m] offset from the target line, + left
