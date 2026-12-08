# FPV Views

Produces two display-only driver streams on the companion (`ros/src/evader_operator`, entry point `fpv`): a downward bore view (`/uav/fpv/bore_rgb`) and a forward+down mux (`/uav/fpv/mux_rgb`), both with a vehicle-state HUD. Never warps frames into `beacon_detector`.

Stabilization, smoothing, and LED-centered zoom research live in [`fpv-stabilization-research.md`](fpv-stabilization-research.md) (building on [`../sensors/camera-attitude-dynamics.md`](../sensors/camera-attitude-dynamics.md)).

## Stream & Mux Pseudocode

```text
on_bore_rgb(img):
  down = stabilize_and_zoom(img, quad_odom, car_odom)
  publish /uav/fpv/bore_rgb = annotate_hud(down, latest_status)

  if fwd_rgb is not None:
    fwd = trim_bottom(resize_to(fwd_rgb, down.size), forward_trim_bottom_frac)
    mux = vstack(fwd, down, seam_line=yellow)
  else:
    mux = down
  publish /uav/fpv/mux_rgb = annotate_hud(mux, latest_status)
```

- **HUD (`fpv_hud.py`, `fpv_overlay.py`):** Polls `status_url` (`http://127.0.0.1:8090/status.json`) for UTC stamp, pause flag, and quad/car arm, mode, voltage, and battery bars.
- **Console binding:** `mjpeg_camera_feeds.py` serves `fpv_bore` and `fpv_mux` as MJPEG.

## Key Parameters

| Parameter | Default | Role |
| :--- | ---: | :--- |
| `crop_frac` | `0.75` | Source fraction kept in CoM crop window |
| `led_threshold` / `led_min_area` | `220` / `4` | LED blob gate on warped gray image |
| `zoom_alpha` / `zoom_lead_s` | `0.12` / `0.25` | EMA gain and relative-velocity lead (s) |
| `hfov_deg` | `60.0` | Pinhole fx/fy for rate projection and warp |
| `forward_trim_bottom_frac` | `0.0` | Bottom fraction trimmed from forward view |
| `sigma` | `0.8` | Post-stabilize Gaussian blur (`0` disables) |
| `attitude_stabilize` / `attitude_ref` | `true` / `nadir` | Enable warp; `nadir` or `smooth` (`attitude_alpha=0.15`) |
| `status_url` / `status_period` | `http://127.0.0.1:8090/status.json` / `0.5` | HUD status poll |
