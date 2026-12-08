# FPV Stabilization, De-Blur, and Zoom (Research)

Research topic exploring display-only image stabilization, smoothing/de-blur, and beacon-centered zoom for the operator's downward FPV view (`evader_operator.fpv_bore_mux` and `evader_py.guidance.fpv_zoom_center`). Display only — never feeds `beacon_detector`.

## Problem

Under pursuit lean and translation, raw downward RGB exhibits roll/pitch ground swim, motion blur, and chase lag that push the car toward the frame edge.

## Current Prototype Pipeline

```text
stabilize_and_zoom(bore_rgb, quad_odom, car_odom):
  if attitude_stabilize and quad_odom is not None:
    H, _ = invert_camera_attitude(quad_odom.R, R_mount, K, ref=attitude_ref)
    bore_rgb = warpPerspective(bore_rgb, H)                    # black borders, no clamp

  com = area_weighted_led_com(gray(bore_rgb) >= led_threshold, led_min_area)
  v_rel_img = project_rel_vel(car_odom.v - quad_odom.v, quad_odom.yaw, quad_odom.z, hfov_deg)
  center = zoom_center.update(com, alpha=zoom_alpha) + zoom_lead_s * v_rel_img

  down = center_crop_and_resize(bore_rgb, center, crop_frac)   # padded outside source
  if sigma > 0:
    down = gaussian_blur(down, sigma)                          # post-warp smoothing
  return down
```

- **Attitude de-rotation:** Uses the pinhole homography in [`../sensors/camera-attitude-dynamics.md`](../sensors/camera-attitude-dynamics.md) (`nadir` or `smooth` spherical EMA).
- **Zoom & translation lead:** Area-weighted LED CoM smoothed by `ZoomCenter` EMA (`zoom_alpha = 0.12`) and led by `zoom_lead_s = 0.25 s` using relative horizontal velocity `v_car - v_quad`.
- **De-blur / smoothing:** Currently a simple post-warp Gaussian blur (`sigma = 0.8`); motion de-blur is uninvestigated.

## Open Research Questions

- **Stamp lag:** Latest-odom policy can add shake when image and odom clocks drift; evaluate image–IMU time sync.
- **De-blur:** Evaluate whether exposure/shutter control or lightweight deconvolution is needed under high-speed pursuit.
- **Calibrated intrinsics:** Replace `hfov_deg` approximation with `/uav/bore_rgb/camera_info`.
