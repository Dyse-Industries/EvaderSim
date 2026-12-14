# Concept of operations: closed-area evasion

## Operation

A quadcopter and rover team must navigate a closed space without the rover getting trapped, stuck, or captured. The quadcopter uses its elevated vantage point to track the arena, localize the rover without GPS, and issue real-time driving commands over radio to keep the rover clear of walls, corners, and adversarial agents.

## Situation

### Operational environment

The mission takes place inside a bounded, GPS-denied area (such as a walled courtyard, warehouse bay, or netted test arena) with hard perimeter walls and corners. Because the rover operates at ground level without GPS or heavy onboard perception, it has limited local situational awareness and cannot reliably track multiple pursuers or plan global escape routes on its own.

The core tactical problem is an **asymmetric pursuit-evasion mismatch**:

* **Rover advantage:** Higher top speed than the adversarial agents, allowing it to open distance on straightaways and wide arcs.
* **Adversary advantage:** Omnidirectional movement with instantaneous direction changes. Unlike the rover—which has a finite turning radius and momentum—pursuers can cut corners sharply and pivot without decelerating.
* **Corner hazard:** If pursuers herd the rover into a corner or pin it against a wall, the rover loses its speed advantage and must slow down or reverse to turn, leading to a stall or capture.

### Operational applications

This concept of operations supports two primary use cases:

1. **GPS-denied scout-and-relay operations:** An aerial vehicle provides persistent overhead situational awareness, off-board localization, and command relay for a low-cost, sensor-light ground vehicle operating in contested, indoor, or urban-canyon spaces.
2. **Autonomous pursuit-evasion benchmarking:** A repeatable testbed for evaluating visual-inertial tracking (RGB and IR), off-board guidance over a radio link, and reactive evasion planners against holonomic pursuers using lead-pursuit guidance.

**Off-board** means off the rover. The computer that localizes the rover and plans its moves is the companion on the quad, which sends steering and throttle to the rover over a radio link. The rover runs only ArduRover on its flight controller.

## Vehicles

* **Quadcopter:** ArduCopter flight controller paired with a companion computer and 4 cameras: bore (downward-facing) IR + RGB and forward-facing IR + RGB.
* **Rover:** 1/8-scale ArduRover with no GPS, controlled via a radio link hosted on the quadcopter.
* **Adversarial agents:** _not restrained by physics_




## Operational concept

The quadcopter acts as the team's eyes and planner while the rover acts as the high-speed ground effector.

1. **Overhead perception and localization:** The quadcopter maintains an elevated hover or slow tracking pattern above rover. Using its bore and forward IR + RGB feeds, the companion computer continuously directs the rover's position and heading. Simulataneously the quadcopter maps the arena, obstacles and adverserial agents. The arena is known at launch and obstacles _may_ be known at launch (expect the unexpected). An underestimate of the number of agents is known at launch (if it says 1, there is at least 1).
2. **Planning and radio control:** The companion computer computes a trajectory that minimizes the probability of getting stuck. Steering and throttle commands are streamed continuously to the ArduRover over the radio link on the quadcopter. A ground control station or user outside the arena may connect to the companion through wifi.


```mermaid
flowchart LR
    subgraph Arena["Closed Arena (GPS-Denied)"]
        R["ArduRover<br/>(1/8 scale, no GPS)"]
        A["Adversarial Agents<br/>(Omnidirectional, RPP)"]
        W["Walls & Corners"]
        R -. "Position & velocity<br/>(target / lead point)" .-> A
        A -. "Intercept pressure" .-> R
    end

    subgraph Quad["Quadcopter (ArduCopter + Companion)"]
        CAM["4x Cameras<br/>Bore IR+RGB / Forward IR+RGB"]
        PERC["Companion: Perception &<br/>Rover Localization"]
        PLAN["Companion: Evasion &<br/>Corner-Avoidance Planner"]
        RAD["Quad-to-Rover Radio Link"]
        CAM --> PERC --> PLAN --> RAD
    end

    Arena -- "Overhead visual & IR observation" --> CAM
    RAD -- "Steering & throttle commands" --> R

```

**Figure 1 — System architecture and closed-loop control.** The quadcopter observes the GPS-denied arena via four RGB/IR cameras, runs localization and evasion planning on its companion computer, and drives the rover over a dedicated radio link.

---

```mermaid
stateDiagram-v2
    [*] --> Acquire: Launch & hover above arena
    Acquire --> OpenTransit: Rover, walls, & agents localized
    OpenTransit --> EvasiveManeuver: Agent within threat radius
    EvasiveManeuver --> OpenTransit: Separation restored & clear of walls
    EvasiveManeuver --> CornerEscape: Wall/corner margin below threshold
    CornerEscape --> EvasiveManeuver: Escaped to open interior
    CornerEscape --> Terminated: Rover stuck or captured
    EvasiveManeuver --> Terminated: Agent hold time reaches τ_cap
    OpenTransit --> Terminated: Mission timer expires (Success)
    Terminated --> [*]

```

**Figure 2 — Tactical evasion state machine.** The companion planner transitions between nominal interior transit, active evasion, and dedicated corner-escape maneuvers to prevent the rover from being pinned against boundaries.

## Scoring

Each run (simulation or live flight) is evaluated over a fixed mission duration $T_{\max}$ to measure both survival and evasion quality.

### Termination conditions

A run ends when any of the following occurs:

* **Mission complete (Success):** The rover survives until $t = T_{\max}$ without being captured or getting stuck.
* **Captured:** For a continuous duration $\tau_{\text{cap}}$, the distance between the rover and at least one adversarial agent remains at or below the capture radius $d_{\text{cap}}$. Any excursion above $d_{\text{cap}}$ resets that agent's hold timer. Capture is declared at the first instant any agent's hold time reaches $\tau_{\text{cap}}$.
* **Stuck:** The rover's ground speed remains below a minimum threshold $v_{\text{stuck}}$ for a continuous duration $\tau_{\text{stuck}}$ (e.g., wedged against a wall or corner).

### Component metrics

Each metric is normalized to the range $[0, 1]$:

| Metric | Symbol | Definition | Purpose |
| --- | --- | --- | --- |
| **Survival ratio** | $S_{\text{time}}$ | $\dfrac{t_{\text{end}}}{T_{\max}}$ | Rewards staying active for the full mission duration. |
| **Pursuer clearance** | $S_{\text{sep}}$ | $\dfrac{1}{T_{\text{run}}} \displaystyle\int_{0}^{t_{\text{end}}} \min\!\left(1,\; \dfrac{d_{\text{adv}}(t) - d_{\text{cap}}}{d_{\text{safe}} - d_{\text{cap}}}\right) dt$ | Rewards maintaining margin above capture distance $d_{\text{cap}}$ up to a comfortable standoff $d_{\text{safe}}$. |
| **Boundary margin** | $S_{\text{bound}}$ | $\dfrac{t_{\text{clear}}}{t_{\text{end}}}$ | Fraction of run time spent outside the wall/corner danger buffer $d_{\text{wall}}$. |
| **Mobility factor** | $S_{\text{mob}}$ | $\dfrac{t_{\text{moving}}}{t_{\text{end}}}$ | Fraction of run time with rover speed above $v_{\text{stuck}}$, penalizing stalls and hesitation. |

### Performance calculation

The overall run score $P \in [0, 100]$ combines the weighted metrics with a terminal outcome multiplier $M_{\text{end}}$:

$$P = 100 \times \left( w_1 S_{\text{time}} + w_2 S_{\text{sep}} + w_3 S_{\text{bound}} + w_4 S_{\text{mob}} \right) \times M_{\text{end}}$$

Recommended baseline parameters:

* **Weights** ($w_1 + w_2 + w_3 + w_4 = 1$): $w_1 = 0.45$ (survival), $w_2 = 0.25$ (pursuer clearance), $w_3 = 0.15$ (boundary margin), $w_4 = 0.15$ (mobility).
* **Capture hold:** $\tau_{\text{cap}}$ on the order of $1$–$2\,\mathrm{s}$ of continuous contact (tune to vehicle scale and sim $\Delta t$).
* **Terminal multiplier ($M_{\text{end}}$):**
* $1.00$ if the rover completes $T_{\max}$.
* $0.75$ if the run ends due to getting stuck.
* $0.50$ if the run ends due to capture.



## Screenshots

**Figure 3 — placeholder.** Overhead of a sim or run: the closed area, the quad, the rover, and one or two pursuing agents. Place the file at `documentation/conops/images/evasion-overhead.png`.

**Figure 4 — placeholder.** The rover evading, clear of the corners, with the agents still in pursuit. Place the file at `documentation/conops/images/evasion-clear-of-corner.png`.