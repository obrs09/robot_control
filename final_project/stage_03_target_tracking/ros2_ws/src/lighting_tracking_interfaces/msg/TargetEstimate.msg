# Only use numeric estimates when valid is true. Header is measurement time.
# Invalid messages clear pose/range instead of republishing stale estimates.
std_msgs/Header header
bool valid
string reason
int32 tag_id
geometry_msgs/Pose pose
float64 range_m
float64 bearing_rad
float64 elevation_rad
float64 reprojection_error_px

