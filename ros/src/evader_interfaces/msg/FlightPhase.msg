# What the setpoint controller should stream. The goal server publishes it.
# goto and hold repeat the pose. follow runs the follow law. idle streams nothing.
string IDLE=idle
string GOTO=goto
string HOLD=hold
string FOLLOW=follow

string phase
geometry_msgs/PoseStamped target
