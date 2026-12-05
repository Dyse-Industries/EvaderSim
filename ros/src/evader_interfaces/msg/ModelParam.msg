# Retained filter parameters for one sample.
# Pose and velocity stay on /ugv/odom. This message carries the names that
# odometry has no field for: camera distortion, camera noise, and IMU
# calibration. status is guess, assumed, example, placeholder, or specified.
std_msgs/Header header
string[] name
float64[] value
string[] status
string[] source
