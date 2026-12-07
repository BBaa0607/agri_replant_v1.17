std_msgs/Header header
string mission_id
uint32 target_id
string node_id
# All coordinates are in the header's ENU frame. The command timestamp is the
# trigger time; release_* is the estimated state after actuator delay.
float64 target_x_m
float64 target_y_m
float64 release_x_m
float64 release_y_m
float64 release_vx_mps
float64 release_vy_mps
float64 release_altitude_m
float64 predicted_impact_x_m
float64 predicted_impact_y_m
float64 assumed_release_delay_s
float64 assumed_fall_time_s
