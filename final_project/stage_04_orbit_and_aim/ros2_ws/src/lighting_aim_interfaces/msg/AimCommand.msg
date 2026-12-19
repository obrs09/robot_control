# A proposal only. The mast manager owns the actuator command topic.
std_msgs/Header header
builtin_interfaces/Time target_stamp
bool valid
bool limited
string reason
float64 pan_rad
float64 tilt_rad

