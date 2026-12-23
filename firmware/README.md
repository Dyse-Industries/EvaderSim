# ArduPilot Firmware

Pins the ArduPilot repository and commit (`Copter-4.7.3` / `Rover-4.7.3`) in [`ardupilot.lock`](ardupilot.lock).

To maintain custom changes, fork `ArduPilot/ardupilot`, commit on a branch, and update `ARDUPILOT_REPO` and `ARDUPILOT_REF` in [`ardupilot.lock`](ardupilot.lock).

## Commands

```bash
evadersim firmware build [copter|rover|all] [--no-cache]
```
