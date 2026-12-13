# evader_operator

Companion operator console: browser keyboard control of the car, camera MJPEG, and FPV.

Runs on the companion (`config:=sim` or `config:=field`) at http://0.0.0.0:8090/.

| Piece | Role |
| :--- | :--- |
| `operator_bridge.py` (`operator_bridge`) | Car controller session, 20 ms radio clock, and the page on port 8090. A lost controller pauses the sim world |
| `car_radio.py` | The car frame (operator sticks, `/ugv/drive_ff`, or neutral) and the backend that sends it (`udp` or `radio`) |
| `mission_link.py` | Follow, hover, and cancel on `/uav/goal_server` |
| `mjpeg_camera_feeds.py` | ROS `sensor_msgs/Image` → MJPEG |
| `fpv.py` (`fpv`) | Attitude-derotate, LED-centered crop, and forward/down mux on `/uav/fpv/*`. Homography: [`perception.ipynb`](../../../analysis/notebooks/perception.ipynb) |
| `gz_client.py` | Sim-only pause/play/step client → `evadersim_py.gz_controls` |
| `maps/` | Per-vehicle channel maps |

The page opens the car session. **Follow rover**, **Hover**, and **Cancel** call `/uav/goal_server` without holding a latch. Cancel does not land. Quad stick control is not on this console until the quad goal server offers an interface for it.

Car sticks go to the quad-mounted RC radio; in sim launch remaps that to UDP `127.0.0.1:5511`. An active `/ugv/drive_ff` trajectory is sent on that radio while the car session is clear.

```bash
ros2 run evader_operator operator_bridge --gz-controls --car-rc-backend udp
ros2 run evader_operator fpv
```
