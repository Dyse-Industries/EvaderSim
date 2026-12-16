# Per-update 8-state rover EKF diagnostics for live plotting and replay analysis.
# header.stamp: measurement or prediction time. header.frame_id: map frame.
std_msgs/Header header

uint8 KIND_PREDICT = 0
uint8 KIND_POSE_6DOF = 1
uint8 KIND_RESET = 2

uint8 update_kind

# State mean [px, py, pz, roll, pitch, yaw, v, steer_rad]
float64[8] state
# Marginal 1-sigma std sqrt(diag(P)) for each state
float64[8] std

# 6DoF pose innovation [px, py, pz, roll, pitch, yaw] (zero for predict/reset)
float64[6] innovation
float64 nis
float64 nis_gate
bool accepted
