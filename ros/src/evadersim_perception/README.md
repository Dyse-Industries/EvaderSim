# evadersim_perception

One camera in, one beacon observation out.

| File | Does |
| :--- | :--- |
| `evadersim_perception/beacon_detector.py` | The node. Subscribes to `image_raw` and `camera_info`, publishes `observation` while active. |
| `evadersim_perception/beacon.py` | The solver: blobs, then P3P, then a match of every LED. No ROS. The tests in `evader-py` import it from here. |

Topics, thresholds, and the LED layout it reads from `evader_py.scenes` are in [`documentation/companion.md`](../../../documentation/companion.md). The node is stateless and does not know the quad pose.
