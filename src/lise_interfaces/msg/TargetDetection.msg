uint8 TARGET_BLUE_SQUARE_2X2 = 1
uint8 TARGET_RED_SQUARE_1X1 = 2

std_msgs/Header header
uint8 target_type
float32 confidence
float32 pixel_u
float32 pixel_v
float32 estimated_side_m
geometry_msgs/Point world_enu
bool locked
