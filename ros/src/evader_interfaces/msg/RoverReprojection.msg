# The rover estimate reprojected into one bore IR frame, as the rover estimator used it.
# Published once per frame the estimator processes while it has an estimate.
# header.stamp: the frame's capture time (the same stamp as its BeaconObservation).
# header.frame_id: the camera optical frame.
std_msgs/Header header

bool updated                          # true when centroids associated and the filter updated

# Rover pose after this frame, in the map (ENU, yaw from east toward north).
float64 x_m
float64 y_m
float64 z_m
float64 roll_rad
float64 pitch_rad
float64 yaw_rad

# 6DoF pose update gating diagnostics (NaN / false when not a pose update).
float64 nis
bool nis_accepted

# The estimated pose's LEDs that fall inside the image, after this frame's update.
int8[] led_ids
geometry_msgs/Point[] reprojected_px  # x = u, y = v, z = depth along the optical axis (m)

# The LEDs this frame's update used, paired with detector centroids.
int8[] matched_led_ids
geometry_msgs/Point[] predicted_px    # before the update (z unused)
geometry_msgs/Point[] centroids_px    # the detector centroid each was paired with (z unused)
float32 rms_residual_px               # RMS of centroid minus prediction; NaN when nothing matched
