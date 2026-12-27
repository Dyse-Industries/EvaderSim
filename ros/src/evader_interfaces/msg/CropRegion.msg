# Bore image region that holds the beacon, padded, in normalized image-plane
# coordinates (x = (u - cx) / fx, y = (v - cy) / fy) of the camera in header.frame_id.
# A boresighted camera maps it into its own pixels with its own intrinsics.
# valid is false on a frame with no beacon solve.
std_msgs/Header header
bool valid
float32 x_min
float32 y_min
float32 x_max
float32 y_max
