# Adapted from AMOVLAB Prometheus under Apache-2.0.
# Source revision 5dcd8cfa764d558f3e15dcb88aa7d49e32c54cce.
std_msgs/Header header

uint8 uav_id
bool connected
bool armed
string mode

uint8 MOCAP=0
uint8 T265=1
uint8 GAZEBO=2
uint8 FAKE_ODOM=3
uint8 GPS=4
uint8 RTK=5
uint8 UWB=6
uint8 VINS=7
uint8 OPTICAL_FLOW=8
uint8 VIOBOT=9
uint8 MID360=10
uint8 BSA_SLAM=11
uint8 PRO_SIM=12
uint8 location_source
bool odom_valid

uint8 GPS_FIX_TYPE_NO_GPS=0
uint8 GPS_FIX_TYPE_NO_FIX=1
uint8 GPS_FIX_TYPE_2D_FIX=2
uint8 GPS_FIX_TYPE_3D_FIX=3
uint8 GPS_FIX_TYPE_DGPS=4
uint8 GPS_FIX_TYPE_RTK_FLOATR=5
uint8 GPS_FIX_TYPE_RTK_FIXEDR=6
uint8 GPS_FIX_TYPE_STATIC=7
uint8 GPS_FIX_TYPE_PPP=8
uint8 gps_status
uint8 gps_num

float32[3] position
float32 range
float32 latitude
float32 longitude
float32 altitude
float32 rel_alt
float32[3] velocity
float32[3] attitude
geometry_msgs/Quaternion attitude_q
float32[3] attitude_rate
float32 battery_state
float32 battery_percentage
