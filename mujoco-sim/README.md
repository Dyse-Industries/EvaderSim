# MuJoCo C++ Simulator (`mujoco-sim`)

Decoupled MuJoCo C++ simulator for EvaderSim supporting:
- **ArduPilot JSON SITL** (`-f JSON`) over UDP for both ArduCopter and ArduRover (lockstep capable).
- **Non-uniform terrain mechanics** via post-collision per-contact overrides (`TerrainHooks`).
- **Quadrotor + 4-wheel suspended rover** in a single MJCF scene (`models/world.xml`).

## Build

Requires CMake 3.20+, a C++20 compiler, and MuJoCo 3.x:

```bash
cmake -S mujoco-sim -B mujoco-sim/build -DMUJOCO_DIR=/path/to/mujoco
cmake --build mujoco-sim/build -j
```

## Run with ArduPilot SITL

Start the simulator:

```bash
./mujoco-sim/build/mujoco_sim --model mujoco-sim/models/world.xml --quad-port 9002 --rover-port 9003
```

In separate terminals, launch ArduCopter and ArduRover against the JSON backend:

```bash
sim_vehicle.py -v ArduCopter -f JSON --sim-address=127.0.0.1 --sim-port-in=9002 --instance=0
sim_vehicle.py -v Rover      -f JSON --sim-address=127.0.0.1 --sim-port-in=9003 --instance=1
```
