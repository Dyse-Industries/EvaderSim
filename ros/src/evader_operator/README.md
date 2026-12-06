# evader_operator

Companion operator console: browser keyboard control of the car, camera MJPEG, and FPV.

Runs on the companion (`config:=sim` or `config:=field`) at http://0.0.0.0:8090/.

| Piece | Role |
| :--- | :--- |
| `operator_bridge.py` (`operator_bridge`) | HTTP/WebSocket page; quad RC via MAVROS override; car RC via `CarRcRadio` |
| `mission_link.py` | Follow car / cancel-and-land via `/uav/mission` services |
| `car_radio.py` | Car radio backends: `udp` (SITL 5511 in sim) or `radio` (field device stub) |
| `mjpeg_camera_feeds.py` | ROS `sensor_msgs/Image` → MJPEG |
| `fpv_bore_mux.py` (`fpv`) | Attitude-derotate then LED-centered bore/mux FPV on `/uav/fpv/*` ([design](../../../documentation/simulation/fpv-design.md)) |
| `fpv_led_zoom.py` | LED CoM crop + ZoomCenter EMA / lead for FPV centering |
| `fpv_overlay.py` | HUD glyphs on FPV RGB |
| `mavros_link.py` | Arm/mode/battery and RC override through MAVROS |
| `gz_client.py` | Sim-only pause/play/step client → `evadersim_py.gz_controls` |
| `maps/` | Per-vehicle channel maps |

The page can start FollowCar or cancel-and-land without taking car control (`POST /mission`). Stick takeover still moves an armed Guided quad to Loiter without landing.
Quad sticks use `/uav/mavros/rc/override`. Car sticks go to the quad-mounted RC radio; in sim launch remaps that to UDP `127.0.0.1:5511`.

```bash
ros2 run evader_operator operator_bridge --gz-controls --car-rc-backend udp
ros2 run evader_operator fpv
python3 -m unittest discover -s ros/src/evader_operator/evader_operator/tests -t ros/src/evader_operator
```
