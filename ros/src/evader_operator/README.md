# evader_operator

Companion-independent sim operator console: browser keyboard control of the rover, camera MJPEG, and FPV.

Runs as a standalone sim-only service (`docker compose --profile operator up operator`) at http://0.0.0.0:8090/.

| Piece | Role |
| :--- | :--- |
| `operator_bridge.py` (`operator_bridge`) | Rover controller session, 20 ms radio clock, and the page on port 8090. A lost controller pauses the sim world |
| `rover_radio.py` | The rover frame (operator sticks, `/ugv/drive_ff`, or neutral) and the backend that sends it (`udp` or `radio`) |
| `operator_client.py` | Follow, hover, and cancel on `/uav/goal_server` |
| `mjpeg_camera_feeds.py` | Downward FPV (`/uav/fpv/bore_rgb`) → the page's one MJPEG |
| `fpv.py` (`fpv`) | Attitude-derotate, crop on the detector's beacon region (`/uav/beacon/crop`), and forward/down mux on `/uav/fpv/*`. Reads Gazebo topics directly (`camera_transport:=gz`, default) with no `ros_gz_bridge` feedthrough. Homography: [`perception.ipynb`](../../../analysis/notebooks/perception.ipynb) |
| `gz_camera_feed.py` | Direct `gz-transport` image subscriber for sim-only FPV |
| `gz_client.py` | Sim-only pause/play/step client → `evadersim_py.gz_controls` |
| `maps/rover.toml` | Rover channel map. The quad map is not loaded |

The page opens the rover session, which holds the rover latch. The header latches the rover or the quad on its own. **Follow rover**, **Hover**, **Cancel**, and **Land** stay enabled; sending one clears the quad latch and then calls `/uav/goal_server`. Cancel does not land. Quad stick control is not on this console until the quad goal server offers an interface for it. On SIGINT the page and FPV stay up until both goal servers have exited, so the stream remains through the quad server's landing.

Rover sticks go to UDP `127.0.0.1:5511` in sim. An active `/ugv/drive_ff` trajectory is sent on that radio while the rover session is clear.

```bash
ros2 launch evader_operator operator.launch.py
```
