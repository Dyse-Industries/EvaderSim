# EvaderSim system

**Status:** Describes the tree as of 2026-12-08 · Light, not traced. Where this page and the code differ, the code is right and this page is stale.

The running system is one companion ROS 2 graph inside the SITL container stack. A quad (ArduCopter) flies over a 1/8 scale car (ArduRover) with no GPS. The quad's bore IR camera sees a 4-LED infrared beacon on the car's roof, and the companion turns each frame into the car's pose in the map frame. The same companion image runs on the Raspberry Pi 5; sim and field differ only by `config:=sim` or `config:=field`. Evasion and traversal planning are off-board too: they will run on the quad's companion, never on the rover.

To run a procedure, follow [`quickstart.md`](quickstart.md). What a result means is [`pipelines.md`](pipelines.md). The rqt layout is [`../ros/src/evader_companion/perspectives/evadersim.perspective`](../ros/src/evader_companion/perspectives/evadersim.perspective).

## The stack that runs

```mermaid
flowchart LR
    subgraph SITL["SITL stack (sim/compose.yaml)"]
        GZ["gz: Gazebo, offroad_drive.sdf"]
        CP["copter: ArduCopter SITL, instance 0"]
        RV["rover: ArduRover SITL, instance 1"]
        BR["clock-bridge: /clock and cameras into ROS"]
        OPS["sim helpers: gz-controls, simcam, rover-model-spawner"]
        RUNS["test runs: evadersim_py"]
    end
    subgraph COMP["companion container (field image)"]
        MR["mavlink-router"]
        MU["mavros /uav"]
        MG["mavros /ugv"]
        BD["beacon_detector"]
        UE["ugv_estimator"]
        GS["uav_goal_server"]
        Mission["uav_mission"]
        SP["uav_setpoint_controller"]
        UI["evader_operator operator console"]
    end
    GZ <--> CP
    GZ <--> RV
    GZ --> BR --> BD --> UE
    CP <--> MR
    RV <--> MR
    MR <--> MU
    MR <--> MG
    MG -- "RC channels" --> UE
    UE -- "/ugv/odom, /ugv/track_status" --> GS
    UE -- "/ugv/odom, /ugv/track_status" --> SP
    Mission -- "FollowCar" --> GS
    UI -- "start / cancel_and_land" --> Mission
    GS -- "mode, arm, takeoff, land, lifecycle" --> SP
    GS -- "lifecycle" --> BD
    SP -- "position and velocity setpoints" --> MU
    MU -- "battery" --> GS
    MG -- "battery" --> GS
    UI -- "rc/override" --> MU
    UI -- "car RC radio / UDP 5511" --> RV
    RUNS -- "RC receiver packets, car (track)" --> RV
```

- **The companion flies the quad** and hosts the operator console. Quad sticks use MAVROS `rc/override`. Car sticks use the quad-mounted RC radio (sim remaps to SITL UDP 5511). Track tests may still write the car RC port directly.
- **The car estimate.** `beacon_detector` solves the beacon pose in the camera optical frame. `ugv_estimator` runs `evader_py.estimation.ekf`: it starts from that pose in the map, predicts on the car's RC command, and updates from associated LED centroids. `/ugv/odom` is the filter mean. See [`../ros/ARCHITECTURE.md`](../ros/ARCHITECTURE.md).
- **The quad.** `uav_mission` is the sole `FollowCar` client (auto-start, operator UI, tests). `uav_goal_server` is the MAVROS server: one goal at a time, GUIDED, arm, takeoff, and land. `uav_setpoint_controller` is the only publisher of position and velocity setpoints, and only while the goal has activated it. A lost track does not end the goal. A low battery on either vehicle does. Taking the sticks moves an armed Guided quad to Loiter without landing; operator cancel-and-land cancels the goal so the server lands.
- **The algorithms** the nodes call live in `evader-py` and are imported, not copied. See [`../evader-py/README.md`](../evader-py/README.md).
- **The boundary.** The companion does not see ground truth. The rule is [`pipelines.md`](pipelines.md).

The index is [`README.md`](README.md). Open items are [`../ros/ARCHITECTURE.md`](../ros/ARCHITECTURE.md#open-items).
