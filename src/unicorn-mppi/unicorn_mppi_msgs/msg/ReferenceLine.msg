# Closed line for the controller to follow, in header.frame_id. All arrays have the same length.
std_msgs/Header header
string name
float32[] x
float32[] y
float32[] speed      # [m/s]
float32[] d_left     # [m] from the line to the left track bound
float32[] d_right
