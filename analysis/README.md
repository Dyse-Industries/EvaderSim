# Analysis

Interactive GNC and algorithm notebooks. Post-run scored analysis is the `evader` command (evader-py); its output is under `sim/results/analysis/`.

## Component notebooks (`notebooks/`)

Each notebook exercises one `evader-py` model or subsystem directly against `Seeds` and replay artifacts, with no ROS or Docker required:

| Notebook | Covers |
| :--- | :--- |
| `beacon.ipynb` | 4-LED beacon geometry, projection, and placement sensitivity |
| `camera.ipynb` | Pinhole intrinsics, distortion, and nadir attitude warp |
| `car.ipynb` | Planar car dynamics (kinematic / single-track), delay, and lag |
| `detector.ipynb` | Blob detection and P3P solve diagnostics |
| `estimator.ipynb` | EKF predict/update, NEES/NIS consistency, and pursuit-tilt stabilization |
| `follow.ipynb` | Viewing-follow guidance law and tracking error |
| `quad.ipynb` | Host quad plant response and lean envelope |
| `rc_mapping.ipynb` | ArduRover manual RC channel mapping, trim, and deadzone |
