# What the setpoint controller should stream. The goal server publishes it.
# mode selects the setpoint primitive (idle, pose, velocity, follow).
# phase carries the goal's custom phase name (e.g. GOTO, HOLD, FOLLOW, CORNER_ESCAPE).
string IDLE=idle
string POSE=pose
string VELOCITY=velocity
string FOLLOW=follow

string mode
string phase
geometry_msgs/PoseStamped target
geometry_msgs/Twist velocity
