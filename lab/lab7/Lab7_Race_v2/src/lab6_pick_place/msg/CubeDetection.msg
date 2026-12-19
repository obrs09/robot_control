# The detector estimates a point; this message carries no measured orientation.
std_msgs/Header header
geometry_msgs/Point position
float64[2] left_pixel
float64[2] right_pixel
float64[2] reprojection_error_px
