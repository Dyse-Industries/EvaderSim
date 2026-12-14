# Concept of operations: traversal

## Operation

A quadcopter and rover team must reach a given destination across open ground that neither vehicle has a map of. An operator gives a nominal path and the destination at the start. The quadcopter uses its elevated vantage point to localize the rover without GPS, find adverse terrain and dynamic obstacles along the way, and issue real-time driving commands over radio to take the rover around them. Pursuit by an adversarial agent is [closed-area evasion](closed-area-evasion.md).

## Situation

### Operational environment

The mission takes place on open, unmapped ground between a start point and a destination. The nominal path is the operator's intent, not a surveyed route: adverse terrain and dynamic obstacles may lie on it. Because the rover operates at ground level without GPS or heavy onboard perception, it cannot localize itself against the path or see far enough ahead to plan around what blocks it.

The core tactical problem is **following a path that was drawn without knowledge of the ground**:

* **Nominal path:** Known at the start, along with the destination. It may cross ground the rover cannot drive.
* **Adverse terrain:** Fixed, not known at the start, and found only once the quadcopter sees it.
* **Dynamic obstacles:** Moving, not known at the start, and able to enter the path after the rover has committed to it.
* **Detour hazard:** Each departure from the nominal path costs time and distance, and a poor detour can leave the rover stuck in the terrain it was avoiding.

### Operational applications

This concept of operations supports two primary use cases:

1. **Scout-and-guide operations:** An aerial vehicle provides overhead situational awareness, off-board localization, and command relay for a low-cost, sensor-light ground vehicle crossing ground that has not been mapped.
2. **Mapless navigation benchmarking:** A repeatable testbed for evaluating visual-inertial tracking (RGB and IR), off-board guidance over a radio link, and path-following planners that must avoid terrain and moving obstacles discovered during the run.

**Off-board** means off the rover. The computer that localizes the rover and plans its moves is the companion on the quad, which sends steering and throttle to the rover over a radio link. The rover runs only ArduRover on its flight controller.

## Vehicles

* **Quadcopter:** ArduCopter flight controller paired with a companion computer and 4 cameras: bore (downward-facing) IR + RGB and forward-facing IR + RGB.
* **Rover:** 1/8-scale ArduRover with no GPS, controlled via a radio link hosted on the quadcopter.
* **Dynamic obstacles:** Moving objects on or near the nominal path. They do not pursue the rover.

## Operational concept

The quadcopter acts as the team's eyes and planner while the rover acts as the ground effector.

1. **Overhead perception and localization:** The quadcopter holds an elevated view above the rover and moves with it along the path. Using its bore and forward IR + RGB feeds, the companion computer continuously tracks the rover's position and heading. At the same time the quadcopter maps the ground ahead, the adverse terrain, and the dynamic obstacles. The nominal path and the destination are known at launch. The terrain and the obstacles are not.
2. **Off-board planning and radio control:** The companion computer computes a trajectory that follows the nominal path where the ground allows and leaves it where adverse terrain or a dynamic obstacle blocks it, then returns to it and continues to the destination. Steering and throttle commands are streamed continuously to the ArduRover over the quadcopter's onboard radio.

```mermaid
flowchart LR
    OP(["Operator"])

    subgraph Ground["Open Ground (No Prior Map)"]
        R["ArduRover<br/>(1/8 scale, no GPS)"]
        T["Adverse Terrain"]
        O["Dynamic Obstacles"]
        D["Destination"]
        R -. "Nominal path" .-> D
        T -. "Blocks path" .-> R
        O -. "Crosses path" .-> R
    end

    subgraph Quad["Quadcopter (ArduCopter + Companion)"]
        CAM["4x Cameras<br/>Bore IR+RGB / Forward IR+RGB"]
        PERC["Companion: Perception &<br/>Rover Localization"]
        PLAN["Companion: Path-Following &<br/>Avoidance Planner"]
        RAD["Quad-to-Rover Radio Link"]
        CAM --> PERC --> PLAN --> RAD
    end

    OP -- "Nominal path & destination" --> PLAN
    Ground -- "Overhead visual & IR observation" --> CAM
    RAD -- "Steering & throttle commands" --> R

```

**Figure 1 — System architecture and closed-loop control.** The quadcopter observes the unmapped ground via four RGB/IR cameras, runs localization and path planning on its companion computer, and drives the rover over a dedicated radio link. The operator supplies the nominal path and the destination once, at the start.

---

```mermaid
stateDiagram-v2
    [*] --> Acquire: Launch & hover above rover
    Acquire --> PathFollow: Rover localized, path & destination received
    PathFollow --> Detour: Terrain or obstacle blocks path ahead
    Detour --> PathFollow: Clear & back on nominal path
    PathFollow --> Terminated: Destination reached (Success)
    Detour --> Terminated: Rover stuck
    PathFollow --> Terminated: Mission timer expires
    Detour --> Terminated: Mission timer expires
    Terminated --> [*]

```

**Figure 2 — Tactical traversal state machine.** The companion planner transitions between following the nominal path and detouring around adverse terrain or a dynamic obstacle until the rover reaches the destination.

## Scoring

Each run (simulation or live flight) is evaluated against a fixed mission time limit $T_{\max}$ to measure both arrival and traversal quality.

### Termination conditions

A run ends when any of the following occurs:

* **Destination reached (Success):** The distance between the rover and the destination falls to or below the arrival radius $d_{\text{dest}}$.
* **Stuck:** The rover's ground speed remains below a minimum threshold $v_{\text{stuck}}$ for a continuous duration $\tau_{\text{stuck}}$ (e.g., bogged in adverse terrain).
* **Timed out:** The run reaches $t = T_{\max}$ before the rover reaches the destination.

### Component metrics

Each metric is normalized to the range $[0, 1]$:

| Metric | Symbol | Definition | Purpose |
| --- | --- | --- | --- |
| **Progress** | $S_{\text{prog}}$ | $1 - \dfrac{\ell(t_{\text{end}})}{\ell(0)}$ | Fraction of the route covered, where $\ell(t)$ is the distance remaining to the destination along the nominal path. |
| **Obstacle clearance** | $S_{\text{obs}}$ | $\dfrac{1}{t_{\text{end}}} \displaystyle\int_{0}^{t_{\text{end}}} \min\!\left(1,\; \dfrac{d_{\text{obs}}(t)}{d_{\text{safe}}}\right) dt$ | Rewards keeping the nearest dynamic obstacle at a comfortable standoff $d_{\text{safe}}$. |
| **Terrain margin** | $S_{\text{terr}}$ | $\dfrac{t_{\text{clear}}}{t_{\text{end}}}$ | Fraction of run time spent outside adverse terrain and its danger buffer $d_{\text{terr}}$. |
| **Mobility factor** | $S_{\text{mob}}$ | $\dfrac{t_{\text{moving}}}{t_{\text{end}}}$ | Fraction of run time with rover speed above $v_{\text{stuck}}$, penalizing stalls and hesitation. |

### Performance calculation

The overall run score $P \in [0, 100]$ combines the weighted metrics with a terminal outcome multiplier $M_{\text{end}}$:

$$P = 100 \times \left( w_1 S_{\text{prog}} + w_2 S_{\text{obs}} + w_3 S_{\text{terr}} + w_4 S_{\text{mob}} \right) \times M_{\text{end}}$$

Baseline parameters:

* **Weights:** $w_1 + w_2 + w_3 + w_4 = 1$. Values are not yet assigned.
* **Terminal multiplier ($M_{\text{end}}$):** $1.00$ if the rover reaches the destination. Values for a stuck run and a timed-out run are not yet assigned.

## Screenshots

**Figure 3 — placeholder.** Overhead of a sim or run: the quad above the rover, the nominal path, and the destination. Place the file at `documentation/conops/images/traversal-overhead.png`.

**Figure 4 — placeholder.** The rover clear of a dynamic obstacle, with adverse terrain in the same view. Place the file at `documentation/conops/images/traversal-obstacle.png`.
