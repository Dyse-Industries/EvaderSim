"""Goal-server concurrency validation mode: exposes races in mission, server, and lock hold."""

from __future__ import annotations

import sys
import threading
import time
import types
from concurrent.futures import Future, ThreadPoolExecutor
from unittest.mock import MagicMock


def _ensure_ros_stubs() -> None:
    """Install minimal ROS 2 stubs when running outside a sourced ROS environment."""
    if "rclpy" in sys.modules:
        return
    for name in (
        "rclpy",
        "rclpy.action",
        "rclpy.action.server",
        "rclpy.callback_groups",
        "rclpy.duration",
        "rclpy.exceptions",
        "rclpy.executors",
        "rclpy.node",
        "rclpy.parameter",
        "rclpy.qos",
        "diagnostic_msgs",
        "diagnostic_msgs.msg",
        "geometry_msgs",
        "geometry_msgs.msg",
        "lifecycle_msgs",
        "lifecycle_msgs.msg",
        "lifecycle_msgs.srv",
        "mavros_msgs",
        "mavros_msgs.msg",
        "mavros_msgs.srv",
        "nav_msgs",
        "nav_msgs.msg",
        "sensor_msgs",
        "sensor_msgs.msg",
        "std_msgs",
        "std_msgs.msg",
        "std_srvs",
        "std_srvs.srv",
        "evader_interfaces",
        "evader_interfaces.action",
        "evader_interfaces.msg",
        "evader_msg_io",
        "evader_py",
        "evader_py.guidance",
    ):
        mod = types.ModuleType(name)
        sys.modules[name] = mod

    sys.modules["rclpy.node"].Node = object
    sys.modules["rclpy.parameter"].Parameter = MagicMock()
    sys.modules["rclpy.qos"].QoSProfile = MagicMock()
    sys.modules["rclpy.qos"].DurabilityPolicy = MagicMock()
    sys.modules["rclpy.qos"].ReliabilityPolicy = MagicMock()
    sys.modules["rclpy.qos"].qos_profile_sensor_data = MagicMock()
    sys.modules["rclpy.action"].ActionClient = MagicMock()
    sys.modules["rclpy.action"].ActionServer = MagicMock()
    sys.modules["rclpy.action"].CancelResponse = MagicMock()
    sys.modules["rclpy.action"].GoalResponse = MagicMock()
    sys.modules["rclpy.action.server"].ServerGoalHandle = MagicMock()
    sys.modules["rclpy.callback_groups"].ReentrantCallbackGroup = MagicMock()
    sys.modules["rclpy.exceptions"].ParameterUninitializedException = Exception
    sys.modules["rclpy.executors"].ExternalShutdownException = Exception
    sys.modules["rclpy.executors"].MultiThreadedExecutor = MagicMock()
    sys.modules["rclpy.duration"].Duration = MagicMock()
    sys.modules["std_srvs.srv"].Trigger = MagicMock()
    sys.modules["std_msgs.msg"].String = MagicMock()
    sys.modules["geometry_msgs.msg"].PoseStamped = MagicMock()
    sys.modules["geometry_msgs.msg"].Twist = MagicMock()
    sys.modules["mavros_msgs.msg"].State = MagicMock()
    sys.modules["mavros_msgs.srv"].CommandBool = MagicMock()
    sys.modules["mavros_msgs.srv"].CommandTOL = MagicMock()
    sys.modules["mavros_msgs.srv"].MessageInterval = MagicMock()
    sys.modules["mavros_msgs.srv"].SetMode = MagicMock()
    sys.modules["nav_msgs.msg"].Odometry = MagicMock()
    sys.modules["sensor_msgs.msg"].BatteryState = MagicMock()
    sys.modules["diagnostic_msgs.msg"].DiagnosticArray = MagicMock()
    sys.modules["diagnostic_msgs.msg"].DiagnosticStatus = MagicMock()
    sys.modules["diagnostic_msgs.msg"].KeyValue = MagicMock()
    sys.modules["lifecycle_msgs.msg"].State = MagicMock()
    sys.modules["lifecycle_msgs.msg"].Transition = MagicMock()
    sys.modules["lifecycle_msgs.srv"].ChangeState = MagicMock()
    sys.modules["lifecycle_msgs.srv"].GetState = MagicMock()
    sys.modules["evader_interfaces.action"].FollowCar = MagicMock()
    sys.modules["evader_interfaces.action"].HoverAt = MagicMock()
    sys.modules["evader_interfaces.msg"].FlightPhase = MagicMock()
    sys.modules["evader_interfaces.msg"].RoverArmCommand = MagicMock()
    sys.modules["evader_interfaces.msg"].TrackStatus = MagicMock()
    sys.modules["evader_msg_io"].Ros2FlightPhasePub = MagicMock()
    sys.modules["evader_msg_io"].car_estimate_from_odom = MagicMock()
    sys.modules["evader_py.guidance"].viewing_follow = MagicMock()


def test_uav_mission_double_start_follow_race() -> None:
    """Two concurrent start_follow_car calls should not both send a FollowCar goal."""
    _ensure_ros_stubs()
    from evader_guidance.uav_mission import UavMission

    mission = UavMission.__new__(UavMission)
    mission._lock = threading.Lock()
    mission._handle = None
    mission._req_gen = 0
    mission._active_kind = ""
    mission._done = True
    mission._hover_parked = False
    mission._message = ""
    mission._state = "idle"
    mission._goal_phase = ""
    mission._pose = None
    mission._state_pub = MagicMock()
    mission._phase_pub = MagicMock()
    mission.get_logger = MagicMock()
    mission.get_parameter = lambda name: MagicMock(value=5.0 if name == "server_wait_s" else 60.0)

    sent_goals = 0
    sent_lock = threading.Lock()

    def slow_send_goal_async(_goal: object, feedback_callback: object = None) -> Future[object]:
        nonlocal sent_goals
        with sent_lock:
            sent_goals += 1
        time.sleep(0.05)
        fut: Future[object] = Future()
        handle = MagicMock(accepted=True)
        handle.get_result_async.return_value = Future()
        fut.set_result(handle)
        return fut

    client = MagicMock()
    client.wait_for_server.return_value = True
    client.send_goal_async.side_effect = slow_send_goal_async
    mission._client = client

    with ThreadPoolExecutor(max_workers=2) as pool:
        f1 = pool.submit(mission._start_follow, "op1")
        f2 = pool.submit(mission._start_follow, "op2")
        r1, r2 = f1.result(), f2.result()

    assert sent_goals == 1, f"expected 1 FollowCar goal, got {sent_goals} ({r1}, {r2})"


def test_lock_hold_thread_safety() -> None:
    """LockHold.observe() and snapshot() must remain consistent under concurrent access."""
    from evadersim_py.ros_flight import LockHold

    lh = LockHold()
    errors: list[str] = []

    def writer() -> None:
        for _ in range(5000):
            lh.observe(1)
            lh.observe(2)

    def reader() -> None:
        for _ in range(5000):
            snap = lh.snapshot()
            frac = snap["locked_frac"]
            if frac is not None and not (0.0 <= frac <= 1.0):
                errors.append(f"invalid locked_frac={frac}")

    t1 = threading.Thread(target=writer)
    t2 = threading.Thread(target=reader)
    t1.start()
    t2.start()
    t1.join()
    t2.join()
    assert not errors, errors[:5]
