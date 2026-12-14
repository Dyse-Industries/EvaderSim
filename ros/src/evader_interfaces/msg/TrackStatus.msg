# Rover track state published by the rover estimator.
uint8 ACQUIRING = 0
uint8 LOCKED = 1
uint8 COASTING = 2
uint8 LOST = 3

std_msgs/Header header
uint8 state
builtin_interfaces/Duration time_since_fix
float64 height_above_beacon_m           # fused UAV height above the beacon plane
float64 height_variance_m2
