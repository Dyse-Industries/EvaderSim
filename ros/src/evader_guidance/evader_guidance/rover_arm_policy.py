"""FollowCar → rover arm command policy (pure; no ROS)."""

from __future__ import annotations

# Match evader_interfaces/msg/RoverArmCommand.msg and TrackStatus.msg.
RELEASE = 0
DISARM = 1
ARM = 2

TRACK_ACQUIRING = 0
TRACK_LOCKED = 1
TRACK_COASTING = 2
TRACK_LOST = 3

# (following, idle, track_state) → RoverArmCommand
ROVER_ARM_COMMAND = {
    # Server idle: hand rover arming back to the operator (sticks win).
    # Track and the following flag do not matter once the action is over.
    (False, True, None): RELEASE,
    (False, True, TRACK_ACQUIRING): RELEASE,
    (False, True, TRACK_LOCKED): RELEASE,
    (False, True, TRACK_COASTING): RELEASE,
    (False, True, TRACK_LOST): RELEASE,
    (True, True, None): RELEASE,
    (True, True, TRACK_ACQUIRING): RELEASE,
    (True, True, TRACK_LOCKED): RELEASE,
    (True, True, TRACK_COASTING): RELEASE,
    (True, True, TRACK_LOST): RELEASE,
    # Action running but not yet (or no longer) in FOLLOW: keep the rover
    # forced disarmed so connect/arm/takeoff/land cannot roll the car.
    (False, False, None): DISARM,
    (False, False, TRACK_ACQUIRING): DISARM,
    (False, False, TRACK_LOCKED): DISARM,
    (False, False, TRACK_COASTING): DISARM,
    (False, False, TRACK_LOST): DISARM,
    # FOLLOW with a held track: arm the rover so the drive loop may run.
    (True, False, TRACK_LOCKED): ARM,
    (True, False, TRACK_COASTING): ARM,  # brief coast still counts as held
    # FOLLOW without a held track: disarm so the car stays put until re-lock.
    (True, False, TRACK_ACQUIRING): DISARM,
    (True, False, TRACK_LOST): DISARM,
    (True, False, None): DISARM,  # track topic not received yet
}
