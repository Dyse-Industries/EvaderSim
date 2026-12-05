# One bore IR frame processed by the beacon detector.
# header.stamp: frame capture time. header.frame_id: camera optical frame.
std_msgs/Header header

uint32 n_blobs                          # blobs found before identification
geometry_msgs/Point[] centroids_px      # raw pixel centroids (x = u, y = v, z unused)
int8[] led_ids                          # LED index per centroid, -1 if unidentified

bool pose_valid                         # false when PnP did not run or failed
geometry_msgs/PoseWithCovariance pose   # beacon frame in the camera optical frame
float32 reprojection_rms_px
