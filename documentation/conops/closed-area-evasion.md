# Concept of operations: closed-area evasion

**Status:** Operational concept, 2026-12-04. This page states the operation. The running stack is [`system.md`](../system.md). The other scenario is [traversal](traversal.md).

## Operation

The quad and the car are in a small closed area. One or two adversarial agents pursue the car. The quad holds an elevated view and commands the car. The car evades the agents and stays out of the corners. Open-ground traversal, with terrain and dynamic obstacles and with no adversarial agents, is [traversal](traversal.md).

## Vehicles

- **Quad.** ArduCopter. Elevated view. Commands the car.
- **Car.** 1/8 scale ArduRover, no GPS. Drives the evasion on the quad's commands.
- **Adversarial agents.** One or two. They pursue the car. Their vehicle type is unset.

## Operational concept

```mermaid
flowchart LR
    subgraph ENV ["Operating environment: small closed area"]
        ADV["1 or 2 adversarial agents"]
        SOI[["Quad and car (SoI)"]]
    end
    ADV ==>|"S2.1 pursuit"| SOI
```

*Figure 1. Operational concept of the quad and the car in a small closed area while adversarial agents pursue the car (S2).* The command from the quad to the car, and the corners of the area, stay off this boundary. Figure 2 shows the command. The corner bound is in the steps below.

| ID | Scenario | Steps |
| :--- | :--- | :--- |
| S2 | Closed-area evasion | S2.1 pursuit |

## Situation

```mermaid
flowchart LR
    subgraph AREA ["Small closed area"]
        ADV["1 or 2 adversarial agents"] -->|"pursuit"| CAR["Car"]
    end
    Q["Quad"] -->|"command"| CAR
```

*Figure 2. Inside the closed area, one or two adversarial agents pursue the car. The quad commands the car from above.*

1. The quad, the car, and one or two adversarial agents are in the closed area.
2. The agents pursue the car.
3. The quad commands the car from the elevated view.
4. The car evades the agents. The commands keep the car out of the corners.

## Screenshots

**Figure 3 — placeholder.** Overhead of a sim or run: the closed area, the quad, the car, and one or two pursuing agents. Place the file at `documentation/conops/images/evasion-overhead.png`.

**Figure 4 — placeholder.** The car evading, clear of the corners, with the agents still in pursuit. Place the file at `documentation/conops/images/evasion-clear-of-corner.png`.
