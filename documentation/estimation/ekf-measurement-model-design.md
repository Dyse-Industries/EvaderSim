# EKF Measurement Model

Beacon pixel measurement model stepped by `ugv_estimator` (`evader_py.estimation.ekf_measurement`, float64). Integration and verification live in [`evader-ekf-design.md`](evader-ekf-design.md).

Depends on the physical sensor models:
- **IR camera & 4-LED beacon projection/noise:** [`../sensors/ir-camera-beacon-model.md`](../sensors/ir-camera-beacon-model.md)
- **Quad pose & camera extrinsics:** [`../sensors/quad-pose-sensors.md`](../sensors/quad-pose-sensors.md)

## Filter Measurement Form

Using the sensor observation equation \(y = h(x, e, f) + v\) from `ir-camera-beacon-model.md` and camera pose \(T_{\mathrm{cam}}^{\mathrm{world}}\) from `quad-pose-sensors.md`:

- **Pixel \(R\):** \(\sigma_c^2 I_{2m}\) over the \(m\) associated LEDs, with \(\sigma_c\) = `cam_sigma_px` (4 px in sim.yaml), plus one whole-frame shift shared by every LED for the quad camera-pose error: `cam_pose_sigma_px` + `cam_pose_sigma_per_rad_px` × quad tilt per (u, v) (`ekf_measurement.camera_pose_sigma`). Unmatched predicted LEDs are omitted.
- **Update:** Joseph form, \(P^+ = (I-KH)P(I-KH)^\top + KRK^\top\).
- **Pose \(R_{\mathrm{pose}}\):** 6×6 diagonal AWGN on translation and Rodrigues vector (unused as recurring update).

## Step Pseudocode

```text
pixel_measurement(car_pose, centroids_px, led_ids, camera_pose, sensor_model, gate_px):
  if camera_pose is None:
    return NoMeasurement.CAMERA_POSE_UNAVAILABLE

  # Project 4-LED beacon via ir-camera-beacon-model.md
  predicted = sensor_model.project_leds(car_pose, camera_pose)

  if led_ids provided:
    pairs = [(predicted[id], c) for (id, c) in zip(led_ids, centroids_px)]   # no gate on labeled pairs
  else:
    pairs = greedy_nearest_within_gate(predicted, centroids_px, gate_px)

  if len(pairs) == 0:
    return NoMeasurement.NO_ASSOCIATION

  z = stack([c for (_, c) in pairs])
  h = stack([p for (p, _) in pairs])
  H = d(h)/d(car_pose)                                # nonzero on X, Y, phi, cg_height
  R = diag(sensor_model.sigma_c^2, ...)
  return PixelUpdate(residual=z - h, H=H, R=R)
```

## Open

- `pose_correction` planar separation bound [5].
- Whether beacon range \(\sigma_Z = Z^2 \sigma_c / (f \rho_{\mathrm{rms}})\) should be fused as a separate height measurement.

## References

[5] T. Collins and A. Bartoli, "Infinitesimal Plane-Based Pose Estimation," *IJCV*, vol. 109, pp. 252–286, 2014.

## Notebooks

- **Analysis notebook** (`analysis/notebooks/estimator.ipynb`): Prints one run's `estimator` stats file and NIS/NEES fractions. It does not split common-mode from differential NIS.
- **Sizing & tuning** (`analysis/tuning/`): Shared camera-pose `R` (`(sigma_cu_px, sigma_cv_px)`, `sigma_led_px`, optional tilt-scale slope) fit from **Bag** frame-averaged centroid shift std vs. per-LED shape std (`truth.jsonl` projected through recorded camera pose), stratified by quad tilt after `stamp_lag_s` correction.
