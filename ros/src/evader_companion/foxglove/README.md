# Foxglove developer layout

`evadersim.json` is a layout exported from the Foxglove desktop app (Layouts, Export to file).
Edit it in the app and export again over this file; it is not meant to be edited by hand.

1. Start the sim. The companion runs `foxglove_bridge` on port 8765 (launch arg `foxglove`).
2. In the Foxglove desktop app: Open connection, Foxglove WebSocket, `ws://localhost:8765`
   (sim on the Mac) or `ws://<pi address>:8765` (field). A browser address bar shows nothing.
3. Layouts, Import from file, `evadersim.json`.

The rover URDF layer reads `/ugv/robot_description` with frame prefix `ugv/`, matching the
companion's robot_state_publisher.

The 3D panels also draw:

| Topic | What it is |
| :--- | :--- |
| `/ugv/path_actual` | Where the rover model has been (Gazebo pose, map frame, orange) |
| `/uav/path_actual` | Where the quad model has been (Gazebo pose, map frame, cyan) |
| `/uav/beacon/pose_reprojection` | Detector pose in the map: a magenta arrow on the beacon, and a sphere on each LED |

The trails are the sim vehicles. The markers are that pose put through the camera pose, so a
solve that matches the camera model sits on the rover trail. The beacon origin is above the
rover model origin by the beacon height (0.13 m in sim), so the markers sit that far above
the trail. The trails exist in the sim only; the markers publish whenever the detector has a
pose and the camera TF is up.
