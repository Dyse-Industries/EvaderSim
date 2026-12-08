# Simulation

Requirements and the host plant. How to start the containers and what each container is: [`../../sim/README.md`](../../sim/README.md).

| Page | Read it for |
| :--- | :--- |
| [`quad-plant-design.md`](quad-plant-design.md) | The host quad plant (`evader_py.host.plant.quad`). Not the SITL quad. |
| [`rc-operator-input-design.md`](rc-operator-input-design.md) | Operator RC path. The console is [`evader_operator`](../../ros/src/evader_operator/README.md). |
| [`fpv-design.md`](fpv-design.md) | Driver FPV streams, mux, and HUD |
| [`fpv-stabilization-research.md`](fpv-stabilization-research.md) | Research: FPV attitude de-rotation, de-blur, and LED-CoM zoom |
| [`bevy-rapier-sitl-design.md`](bevy-rapier-sitl-design.md) | Proposal to replace Gazebo with Bevy + Rapier3D and Dyse Robotics URDFs. |
| [`ml-model-backend-proposal.md`](ml-model-backend-proposal.md) | Proposal: opt-in ML/TensorFlow backend at the artifact boundary (deferred). |

Back to [`../README.md`](../README.md).
