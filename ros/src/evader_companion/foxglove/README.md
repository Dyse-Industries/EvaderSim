# Foxglove developer layout

`evadersim.json` is a layout exported from the Foxglove desktop app (Layouts, Export to file).
Edit it in the app and export again over this file; it is not meant to be edited by hand.

1. Start the sim. The companion runs `foxglove_bridge` on port 8765 (launch arg `foxglove`).
2. In the Foxglove desktop app: Open connection, Foxglove WebSocket, `ws://localhost:8765`
   (sim on the Mac) or `ws://<pi address>:8765` (field). A browser address bar shows nothing.
3. Layouts, Import from file, `evadersim.json`.

The rover URDF layer reads `/ugv/robot_description` with frame prefix `ugv/`, matching the
companion's robot_state_publisher.
