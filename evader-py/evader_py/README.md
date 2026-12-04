# evader_py

One module per file. A node imports the first group. The rest run on the host, in notebooks, or inside `ekf`.

| Module | Does |
| :--- | :--- |
| `scenes` | The one coefficient set, the sim cameras, and the beacon layouts |
| `process` | Planar car: delay, scale, lag, then a kinematic or single-track chassis |
| `ekf` | Predict, then a pixel update on the centroids that associate |
| `rc` | Steering and throttle from the car's RC channels, as ArduRover Manual does |
| `follow` | Where the quad should sit to see the car, and the velocity command that takes it there |
| `geometry` | Frames and the pinhole. Used by `process`, `scenes`, and `measurement` |
| `record` | One provenance row per coefficient |

| Module | Does | Who calls it |
| :--- | :--- | :--- |
| `measurement` | Predicted beacon pixels, the pose measurement, and association | `ekf`, on each pixel update |
| `quad` | Host quad plant. Example coefficients | `scenario` |
| `consistency` | NEES, NIS, and the chi-square band. Statistics, not a pass line | notebooks, `scenario` |
| `scenario` | Host runner: scripted car, quad plant, filter, many seeds | you, from the command line |
| `replay` | One self-contained HTML page for a runner folder | you, or `scenario --replay` |
| `tracking` | Viewing-setpoint error after a position loop has run. Nothing here is fed back | host checks |
| `analyze` | One bag: filter consistency and follow tracking, one folder | you, `python -m evader_py.analyze` |

Written models for each of these are [`documentation/algorithms.md`](../../documentation/algorithms.md).
