# Concept of operations: traversal

**Status:** Operational concept, 2026-12-04. This page states the operation. The running stack is [`system.md`](../system.md). The other scenario is [closed-area evasion](closed-area-evasion.md).

## Operation

The quad and the car traverse to a given destination. An operator gives a nominal path and the destination at the start. Neither vehicle starts with a map of the ground. Adverse terrain and dynamic obstacles may lie along the way. The quad holds an elevated view and commands the car. The car drives. Pursuit by an adversarial agent is [closed-area evasion](closed-area-evasion.md).

## Vehicles

- **Quad.** ArduCopter. Elevated view. Commands the car.
- **Car.** 1/8 scale ArduRover, no GPS. Drives on the quad's commands.

## Operational concept

```mermaid
flowchart LR
    subgraph ENV ["Operating environment: open ground, adverse terrain, no prior map"]
        OP(["Operator"])
        SOI[["Quad and car (SoI)"]]
        OB["Dynamic obstacle"]
    end
    OP -->|"S1.1 nominal path and destination"| SOI
    OB ==>|"S1.2 obstacle motion"| SOI
    subgraph KEY ["Legend"]
        K1[" "] -->|"information"| K2[" "]
        K3[" "] ==>|"motion"| K4[" "]
    end
```

*Figure 1. Operational concept of the quad and the car on open ground during traversal (S1).* The command from the quad to the car stays inside the pair. Figure 2 shows it.

| ID | Scenario | Steps |
| :--- | :--- | :--- |
| S1 | Traversal | S1.1 path and destination, S1.2 obstacle motion |

## Situation

```mermaid
flowchart LR
    START["Start"] --> NOM["Nominal path"] --> DEST["Destination"]
    Q["Quad"] -->|"command"| CAR["Car"]
    CAR --- NOM
    TERR["Adverse terrain"] --- NOM
    OB["Dynamic obstacle"] --- NOM
```

*Figure 2. The car drives from the start toward the destination on the nominal path. The quad commands the car. Adverse terrain and a dynamic obstacle may lie on that path.*

1. The operator gives the nominal path and the destination. Neither vehicle has a map of the ground.
2. The car drives from the start along the nominal path. The quad commands it from the elevated view.
3. Where adverse terrain or a dynamic obstacle lies on that path, the command takes the car around it and on to the destination.
4. The run ends when the car reaches the destination.

## Screenshots

**Figure 3 — placeholder.** Overhead of a sim or run: the quad above the car, the nominal path, and the destination. Place the file at `documentation/conops/images/traversal-overhead.png`.

**Figure 4 — placeholder.** The car clear of a dynamic obstacle, with adverse terrain in the same view. Place the file at `documentation/conops/images/traversal-obstacle.png`.
