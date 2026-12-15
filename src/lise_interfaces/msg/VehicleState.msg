std_msgs/Header header

bool connected
bool armed
bool guided
bool land_detected
bool failsafe_active
string flight_mode

geometry_msgs/Point position_enu
geometry_msgs/Vector3 velocity_enu

float32 roll_rad
float32 pitch_rad
float32 yaw_enu_rad

float64 latitude_deg
float64 longitude_deg
float32 relative_alt_m

float32 battery_voltage_v
float32 battery_remaining_pct
