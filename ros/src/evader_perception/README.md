# evader_perception

| File | Does |
| :--- | :--- |
| `evader_perception/beacon_detector.py` | IR frames → beacon observation while a goal activates it |
| `evader_perception/bore_stabilize.py` | Attitude-derotate bore IR/RGB; publish stabilized images + optical TFs |

Beacon algebra (`detect_leds`, `solve_beacon`) lives in `evader_py.estimation.beacon`.
Attitude warp math lives in `evader_py.estimation.attitude_warp`.

## bore_stabilize (isolation)

Companion remaps are not wired yet. Run the node alone against bag-played topics:

```bash
ros2 run evader_perception bore_stabilize
```

Defaults:

| Direction | Topic / frame |
| :--- | :--- |
| in | `/uav/bore_ir/image_raw`, `/uav/bore_ir/camera_info` |
| in | `/uav/bore_rgb/image_raw` |
| in | `/uav/mavros/local_position/odom` |
| out | `/uav/bore_ir/image_stabilized`, `/uav/bore_ir/camera_info_stabilized` |
| out | `/uav/bore_rgb/image_stabilized` |
| TF | `uav/base_link` → `uav/bore_ir_stabilized_optical` (and RGB analog) |

`attitude_stabilize:=false` publishes passthrough images with the physical mount rotation on the stabilized child frames.

Host / harness path (no ROS): `Estimator.run(..., stabilize=True)` derotates P1 replay centroids into a nadir frame and rewrites camera poses to match. Pursuit-tilt before/after on sim replay folders: `tests/harness/test_stabilizer_pursuit_tilt.py`.

Topics and detector wiring for production live in [`documentation/companion.md`](../../../documentation/companion.md) once remapped.
