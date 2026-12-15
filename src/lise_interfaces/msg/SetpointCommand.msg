uint8 MODE_POSITION = 0
uint8 MODE_POSITION_VELOCITY = 1
uint8 MODE_VELOCITY = 2

uint8 control_mode
geometry_msgs/Point position_enu
geometry_msgs/Vector3 velocity_enu
bool use_yaw
float32 yaw_enu_rad
