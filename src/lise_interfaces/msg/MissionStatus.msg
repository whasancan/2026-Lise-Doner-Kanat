uint8 MISSION_NONE = 0
uint8 MISSION_1 = 1
uint8 MISSION_2 = 2

std_msgs/Header header
uint8 mission_id
string state
float32 elapsed_s
uint8 lap
bool vision_enabled
bool red_payload_dropped
bool blue_payload_dropped
float32 min_pole_clearance_m
string message
