# One tracked obstacle, in the frame of the enclosing ObstacleArray header.
uint32 id
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
float64 radius_m
float64[9] position_covariance          # row-major x, y, z
bool is_static
