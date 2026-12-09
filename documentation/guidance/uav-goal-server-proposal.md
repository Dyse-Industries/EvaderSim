# UAV Goal Server: Preemptible State Machine, Guaranteed-Land Shutdown & Rover Release

**Status:** Priority proposal

## Motivation & Current Gaps

1. **Goals auto-land on completion and cannot switch to mid-air `HOVER`:** Today every goal (`FollowCar`, `HoverAt`) automatically calls `_land()` when its timer expires or when canceled, and `_takeoff()` unconditionally calls `CommandTOL`. Goals cannot finish into a stationary airborne hover, cannot chain cleanly into a `ReturnHome` goal, and cannot switch from `FollowCar` to `HOVER` from the operator UI without landing and disarming.
2. **Hardcoded goal phases coupled to setpoint streaming:** `uav_goal_server` duplicates the outer flight envelope across `_execute` and `_execute_follow`, and `FlightPhase.msg` conflates goal phase labels (`goto`, `hold`, `follow`) with what `uav_setpoint_controller` streams. Goals with custom phase graphs (evasion, traversal, scratch rover Driven/Guided runs) cannot add phases without modifying `FlightPhase.msg` and `uav_setpoint_controller`.
3. **Shutdown `LAND` is not guaranteed:** On `docker stop` / `evadersim stop` (`SIGINT` to `ros2 launch`), node crash, or DDS failure, `uav_goal_server`, `mavros_node`, and `mavlink-routerd` receive shutdown signals simultaneously and `rclpy.ok()` flips to `False`. Today `_land()` depends on a synchronous ROS 2 service call (`/uav/mavros/set_mode`) and a `while rclpy.ok():` loop—so container teardown or a dead `mavros_node` can prevent `LAND` from ever reaching ArduCopter.
4. **Rover locked out against operator takeover:** `rover_arm_policy.py` and `RoverArmAuthority` force `DISARM` and clamp steering/throttle to neutral whenever `uav_goal_server` is in `HoverAt`, `CONNECT`/`ARM`/`TAKEOFF`/`LAND`, or `FollowCar` with `ACQUIRING`/`LOST` track. Until off-board rover guidance lands, operator input is the sole driving authority and must never be locked out by quad goal state.

---

## 1. Two-Layer Goal Envelope & Custom Phase Abstraction

Separate **flight-envelope lifecycle** (owned once by `uav_goal_server`) from **goal-specific phases** (owned by each `GoalProgram`), and separate **custom phase names** from **setpoint controller primitives**.

### 1.1 Outer Server Envelope State Machine

`CONNECT` runs once at startup (and on ground link recovery). On the ground, the server waits in `LANDED_ARMED` (landed + armed idle, no goal). Because **no goal runs on the ground**, accepting any flight goal from `LANDED_ARMED` launches first (`TAKEOFF` → `ACTIVE_GOAL`). When a goal finishes, the server **reverts to airborne `HOVER` instead of auto-landing**—landing happens only when explicitly commanded (`cancel_and_land` / `Land` goal) or on a safety fault (`BatteryLow`, mode loss, or `EMERGENCY_SHUTDOWN`):


```mermaid
stateDiagram-v2
    [*] --> CONNECT

    state CONNECTED {
        [*] --> ARM
        ARM --> LANDED_ARMED: GUIDED and armed on ground, wait for goal
        LANDED_ARMED --> ARM: FCU ground DISARM_DELAY

        LANDED_ARMED --> TAKEOFF: Goal accepted, launch first
        TAKEOFF --> ACTIVE_GOAL: Climb altitude reached

        state ACTIVE_GOAL {
            [*] --> InitialPhase
            InitialPhase --> CustomPhase: GoalProgram tick
            CustomPhase --> [*]: Goal done
        }

        ACTIVE_GOAL --> HOVER: Goal done or Hover command, hold pose
        HOVER --> ACTIVE_GOAL: Goal accepted
        ACTIVE_GOAL --> ACTIVE_GOAL: Preempt with new goal

        TAKEOFF --> LANDING: cancel_and_land or BatteryLow
        ACTIVE_GOAL --> LANDING: cancel_and_land, Land goal, mode loss, or BatteryLow
        HOVER --> LANDING: cancel_and_land, Land goal, mode loss, or BatteryLow

        LANDING --> ARM: Touchdown, re-arm to LANDED_ARMED
    }

    CONNECTED --> CONNECT: FCU link lost on ground
    CONNECTED --> EMERGENCY_SHUTDOWN: Signal, exception, or container stop
    EMERGENCY_SHUTDOWN --> [*]
```

### 1.2 `GoalProgram` Interface & Decoupled `FlightPhase`

`uav_setpoint_controller` only needs to know **which control primitive** to stream (`idle`, `pose`, `velocity`, `follow`), never the name of a goal's custom phase:

- **`FlightPhase.msg` split:**
  - `string mode` — setpoint primitive consumed by `uav_setpoint_controller`: `IDLE` (`"idle"`), `POSE` (`"pose"`, streams `target`), `VELOCITY` (`"velocity"`, streams `twist`), or `FOLLOW` (`"follow"`, runs `viewing_follow` on the rover estimate).
  - `string phase` — arbitrary custom phase identifier owned by the active goal (e.g., `"GOTO"`, `"HOLD"`, `"FOLLOW"`, `"CORNER_ESCAPE"`, `"DETOUR"`), forwarded to action `feedback.phase`, `/uav/mission/goal_phase`, operator HUD, and recorded bags.
  - `geometry_msgs/PoseStamped target` / `geometry_msgs/Twist velocity` — active command payload for `POSE` / `VELOCITY` modes.

```python
class SetpointMode(StrEnum):
    IDLE = "idle"
    POSE = "pose"
    VELOCITY = "velocity"
    FOLLOW = "follow"


@dataclass(frozen=True)
class SetpointDirective:
    mode: SetpointMode
    target: PoseStamped | None = None
    velocity: Twist | None = None


@dataclass(frozen=True)
class PhaseOutcome:
    phase: str  # current or next custom phase name
    setpoint: SetpointDirective  # primitive streamed by uav_setpoint_controller
    distance_m: float = math.nan  # action feedback metric
    done: bool = False  # True -> exit ACTIVE_GOAL
    timeout_s: float | None = None  # optional per-phase watchdog


class GoalProgram(Protocol):
    name: str
    climb_height_m: float  # target altitude if launched from ground
    initial_phase: str  # first custom phase upon entering ACTIVE_GOAL

    def tick(self, phase: str, ctx: GoalContext) -> PhaseOutcome: ...
```

The server stays inside `CONNECTED` once `CONNECT` succeeds (`ARM` → `LANDED_ARMED` → `TAKEOFF` → `ACTIVE_GOAL` ↔ `HOVER` → commanded `LANDING` → `ARM`), checking battery, preemption, cancel-and-land, and per-phase watchdogs uniformly across all goals:

| Action / Goal | Custom Phases (`phase`) | Setpoint Primitive (`mode`) & Completion |
| :--- | :--- | :--- |
| `HoverAt` | `GOTO` → `HOLD` | `pose(target)`; reverts to stationary `HOVER` at target on completion |
| `FollowRover` (currently `FollowCar`) | `FOLLOW` (extensible to `ACQUIRE` → `FOLLOW` ↔ `COAST`) | `follow`; reverts to stationary `HOVER` at current pose when `duration_s` ends |
| `ReturnHome` | `TRANSIT_HOME` → `ALIGN_HOME` | `pose(home_above_pad)`; reverts to `HOVER` over launch pad (ready for `Land` / `cancel_and_land`) |
| `Land` / `cancel_and_land` | Enters server `LANDING` (no-op if in `LANDED_ARMED`) | `idle` + ArduCopter `LAND` → touchdown → re-arms to `LANDED_ARMED` |
| Scratch Rover (`Driven` / `Guided`) | `STAGE_OVERHEAD` → `RUN_LEGS` → `SETTLE` | `pose` or `follow` + off-board rover stick/waypoint emitter → reverts to `HOVER` |
| Closed-Area Evasion | `ACQUIRE` → `OPEN_TRANSIT` → `EVASIVE_MANEUVER` ↔ `CORNER_ESCAPE` | `follow` or lookahead `pose` / `velocity` + rover commands → reverts to `HOVER` |
| Open-Ground Traversal | `ACQUIRE` → `PATH_FOLLOW` ↔ `DETOUR` | `follow` or lookahead `pose` / `velocity` + rover commands → reverts to `HOVER` |

### 1.3 Ground Standby (`LANDED_ARMED`), Default `HOVER` & Commanded-Only Landing

- **Ground idle (`LANDED_ARMED`) & launch-on-accept:** Once `CONNECT` establishes FCU telemetry and configures managed nodes, the server arms on the pad into `LANDED_ARMED` (`SetpointMode.IDLE`, waiting for a goal; loops through `ARM` if ArduCopter's ground `DISARM_DELAY` disarms while idle). No goal executes on the ground: accepting any flight `GoalProgram` from `LANDED_ARMED` runs `TAKEOFF` as part of goal acceptance before entering `GoalProgram.initial_phase`.
- **Revert to `HOVER` on completion (never auto-land):** When any `GoalProgram` finishes (`done = True`), the server latches the quad's current `(x, y, z, yaw)` and enters airborne `HOVER` (`SetpointMode.POSE`) rather than landing. Subsequent goals—such as `ReturnHome` after `FollowCar`, or a new `FollowCar` leg—start directly from `HOVER` without `TAKEOFF`.
- **Land only when commanded (or on safety fault):** `LANDING` is entered only on an explicit `cancel_and_land` / `Land` command (or `BatteryLow` / unexpected `GUIDED` mode loss; `ACTIVE_GOAL` never releases an airborne quad without landing). If `cancel_and_land` is invoked while already on the ground in `LANDED_ARMED`, the quad remains on the ground. After touchdown, `LANDING` loops through `ARM` back to `LANDED_ARMED`.
- **Mid-air preemption (`ACTIVE_GOAL` → `ACTIVE_GOAL` / `HOVER`):** Accepting a new `GoalProgram` while in `ACTIVE_GOAL` preempts directly into the incoming `GoalProgram.initial_phase` in flight; requesting **Hover** cancels the active goal into `HOVER` at the current pose without touching `LANDING` or `TAKEOFF`.

---

## 2. Unconditional Shutdown Routine ("Always Land")

### Invariant

No container stop order, dead ROS 2 executor, crashed `mavros_node`, or hung service client may prevent `uav_goal_server` from transmitting `LAND` when exiting while the quad is armed—or while FCU arm state is unknown after initial connection. Only a verified ground `armed == False` state (with no arm command issued since) suppresses the shutdown `LAND` burst.

### Three-Tier Egress (Zero Blocking Dependencies)

The shutdown routine (`_emergency_shutdown()`) is idempotent, runs under a hard wall-clock budget (`<= 300 ms`), and never awaits ROS executor callbacks or `rclpy.ok()`:

1. **Tier 1 — Best-effort ROS fire-and-forget (`0 ms` block):**
   - If the `rclpy` context handle is still valid, publish `/uav/flight_phase = idle`, publish `/uav/rover_arm_command = RELEASE`, and fire `cli_mode.call_async(SetMode.Request(custom_mode="LAND"))` without waiting on the future.
2. **Tier 2 — Direct raw-MAVLink transport burst ("shoot `LAND` into the void"):**
   - Bypass ROS 2 and `mavros_node` entirely. Send a pre-encoded MAVLink v2 frame pair—`SET_MODE` (`base_mode = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED`, `custom_mode = 9` for ArduCopter `LAND`, `target_system = 1`) + `COMMAND_LONG` (`MAV_CMD_NAV_LAND`, `target_system = 1`, `target_component = 1`)—3 times at `20 ms` intervals over raw non-blocking sockets (`timeout = 50 ms`, ignoring `ECONNREFUSED` / `EPIPE` / `OSError`):
     - Primary local router endpoint: `mavlink-routerd` (`127.0.0.1:5790` TCP or a dedicated local UDP endpoint in `config/mavlink-router/{sim,field}.conf`).
     - Sim direct fallback: `127.0.0.1:5762` (SITL TELEM2) in case `mavlink-routerd` exited first.
   - **Launch shutdown ordering (`companion.launch.py`):** Give `mavlink-routerd` a longer `sigterm_timeout` than `uav_goal_server` (or wrap `mavlink-routerd` to ignore the initial `SIGINT` for `1 s`) so the UART/TCP link to the FCU stays open while `uav_goal_server` flushes Tier 2.
3. **Tier 3 — FCU onboard heartbeat failsafe (`SIGKILL` / power-loss backstop):**
   - Enable ArduCopter GCS/companion heartbeat failsafe (`FS_GCS_ENABLE = 1` → `LAND`, `FS_GCS_TIMEOUT`) in the copter parameter set so an uncatchable `SIGKILL`, OOM kill, or companion power loss still lands the quad on the flight controller itself.

### Trigger Hooks

`_emergency_shutdown()` is invoked from all three exit paths (guarded by an atomic `_shutdown_done` latch):

- `signal.signal(signal.SIGINT, ...)` and `signal.signal(signal.SIGTERM, ...)` installed before `rclpy.init()` (chaining to clean node teardown after Tier 2 completes).
- `try ... finally:` around `executor.spin()` in `main()` (catches unhandled exceptions and `ExternalShutdownException`).
- `atexit.register(_emergency_shutdown)` as last-resort interpreter exit coverage.

---

## 3. Rover Operator Availability Policy

Until autonomous rover guidance (Project 4) is active, the human operator (or test driver) is the sole source of rover commands and must be able to take over at any time:

- **Goal server policy (`rover_arm_policy.py`):** Keep `/uav/rover_arm_command` set to `RELEASE` across the entire server lifecycle (`CONNECT`, `ARM`, `LANDED_ARMED`, `TAKEOFF`, `ACTIVE_GOAL`, `HOVER`, and `LANDING`). Do not emit forced `DISARM` from quad flight-phase transitions or camera track drops.
- **Operator bridge (`RoverArmAuthority`):** Under `RELEASE`, `operator_bridge` neither force-disarms `/ugv/mavros/cmd/arming` nor clamps steering/throttle in `gate_pwm()`. `RoverArmCommand.DISARM` remains reserved for explicit emergency-stop / future off-board safety interlocks.
- **Test harness alignment (`smoke_track_runner.py`):** Gate scripted track-drive start on `/uav/mission/goal_phase == "FOLLOW"` and `TrackStatus == LOCKED` rather than waiting on `/uav/rover_arm_command == ARM`, and issue `cancel_and_land` at the end of a track run because `FollowCar` completion now reverts to `HOVER` instead of auto-landing.

---

## 4. Operator UI `Hover` & `Cancel & Land` Controls

With default airborne `HOVER` (§1) and rover `RELEASE` (§3) in place:

1. **`uav_mission.py`:** Expose `/uav/mission/hover` (`std_srvs/srv/Trigger`) alongside `start_follow_car` and `cancel_and_land`. If airborne (`ACTIVE_GOAL` or `HOVER`), `hover` cancels any running goal straight into stationary `HOVER` at the current `(x, y, z, yaw)`; if on the ground in `LANDED_ARMED`, `hover` accepts a `HoverAt` launch to `follow.height_m` above the pad and holds in `HOVER`. `cancel_and_land` commands `LANDING` when airborne and is a safe no-op when already in `LANDED_ARMED`.
2. **`mission_link.py` & `operator_bridge.py`:** Accept `"hover"` in `MissionLink.call()` and `POST /mission` / WebSocket action dispatch.
3. **`page/index.html`:** Add **Hover** next to **Follow rover** and **Cancel & land** (and leave room for **Return home** once `ReturnHome` is added).

## Notebooks

- **Analysis demo** (`analysis/notebooks/follow.ipynb`): Follows the four-section `runs/<run_id>/` and `groups/<group_id>/` skeleton via `evader-py` (top-down UAV-vs-UGV replay with `/ugv/track_status` and camera FOV footprint, target-in-FOV retention and `COASTING` → `LOCKED` vs. `LOST` checks, and pooled `stats/mission.json` / `grade/verdict.json`).
- **Sizing & tuning** (`analysis/tuning/`): Viewing-follow gain, standoff distance, and re-acquisition timeout tuning.
