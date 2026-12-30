# Foxglove developer layout

`evadersim.json` is a layout exported from the Foxglove desktop app (Layouts, Export to file).
Edit it in the app and export again over this file; it is not meant to be edited by hand.

1. Start the sim. The companion runs `foxglove_bridge` on port 8765 (launch arg `foxglove`).
2. In the Foxglove desktop app: Open connection, Foxglove WebSocket, `ws://localhost:8765`
   (sim on the Mac) or `ws://<pi address>:8765` (field). A browser address bar shows nothing.
3. Layouts, Import from file, `evadersim.json`.

The rover URDF layer reads `/ugv/robot_description` with frame prefix `ugv/`, matching the
companion's robot_state_publisher.

The 3D panels also draw the `foxglove_debug` node's views. That node only subscribes; the
estimator, the detector and the sim truth logger do not publish for it. Its topics start with
`/_debug/`, which ROS treats as hidden: `ros2 bag record` skips them, and foxglove_bridge
shows them because the companion launch sets its `include_hidden` parameter.

| Topic | What it is |
| :--- | :--- |
| `/_debug/ugv/path_estimate` | Where the filter has put the rover (`/ugv/odom`, green) |
| `/_debug/ugv/path_actual` | Where the rover model has been (Gazebo pose, sim only, orange) |
| `/_debug/uav/path` | Where the quad has been (mavros `local_position/odom`, cyan; `uav_path_source: sim` uses the Gazebo pose) |
| `/_debug/uav/target` | The target ArduCopter is tracking, FOLLOW included (yellow sphere, with a line from the quad). Drawn at the quad's height |
| `/_debug/beacon/pose` | Detector pose in the map: a magenta arrow on the beacon, and a sphere on each LED |
| `/_debug/beacon/odom` | The same detector pose as odometry. Its covariance is unmeasured, so it has no ellipse |
| `/_debug/ugv/odom` | `/ugv/odom` with any unmeasured (`-1`) axes set to 0. Hidden in the layout: `/ugv/odom` now carries the full pose covariance |

The trails keep a point after 5 cm of motion, at most 4000 points, and republish every 0.2 s.
The markers are the detector pose put through the camera pose at the frame stamp, so a solve
that matches the camera model sits on the rover trail. The beacon origin is above the rover
model origin by the beacon height (0.13 m in sim), so the markers sit that far above the
truth trail. The pixel reprojection stays on `/ugv/evader_estimator/reprojection`, for the IR
reproduction and semantic images.

The 3D panels draw `/ugv/odom` with its covariance on: Foxglove draws the x, y, z position
ellipsoid; orientation variance is not drawn. The image row shows `bore_debug_view`'s
`/uav/bore_ir/reproduction`, `/_debug/bore_ir/residual` and `/uav/bore_ir/semantic_image`.
