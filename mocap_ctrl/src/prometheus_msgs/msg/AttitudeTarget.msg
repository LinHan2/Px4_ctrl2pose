# ENU/FLU roll, pitch and yaw in radians. Throttle is normalized to [0, 1].
std_msgs/Header header
float64 roll
float64 pitch
float64 yaw
float64 throttle
# ID of the UAVCommand used to compute this target.
uint32 command_id
