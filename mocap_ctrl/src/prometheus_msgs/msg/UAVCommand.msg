# Adapted from AMOVLAB Prometheus under Apache-2.0.
# Source revision 5dcd8cfa764d558f3e15dcb88aa7d49e32c54cce.
std_msgs/Header header

uint8 INIT_POS_HOVER=1
uint8 CURRENT_POS_HOVER=2
uint8 LAND=3
uint8 MOVE=4
uint8 USER_MODE=5
uint8 agent_cmd

uint8 DEFAULT_CONTROL=0
uint8 ABSOLUTE_CONTROL=1
uint8 EXIT_ABSOLUTE_CONTROL=2
uint8 control_level

uint8 XYZ_POS=0
uint8 XY_VEL_Z_POS=1
uint8 XYZ_VEL=2
uint8 XYZ_POS_BODY=3
uint8 XYZ_VEL_BODY=4
uint8 XY_VEL_Z_POS_BODY=5
uint8 TRAJECTORY=6
uint8 XYZ_ATT=7
uint8 LAT_LON_ALT=8
uint8 move_mode

float32[3] position_ref
float32[3] velocity_ref
float32[3] acceleration_ref
float32 yaw_ref
bool yaw_rate_mode
float32 yaw_rate_ref
float32[4] att_ref
float64 latitude
float64 longitude
float64 altitude
uint32 command_id
