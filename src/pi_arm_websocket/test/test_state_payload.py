import asyncio
import itertools
import json
from unittest.mock import AsyncMock

from pi_arm_interfaces.msg import RobotState
from pi_arm_websocket.gateway import WebSocketGateway
from pi_arm_websocket.state_payload import robot_state_payload


class _Bridge:
    def __init__(self, state):
        self._state = state
        self.hardware_type = "mock"
        self.read_only = False
        self.commissioning = False

    def state_snapshot(self):
        return self._state


def test_blocked_state_send_does_not_queue_history_or_stall_other_clients():
    async def check():
        gateway = WebSocketGateway(_Bridge(None))
        release = asyncio.Event()
        slow, fast = AsyncMock(), AsyncMock()

        async def blocked(_):
            await release.wait()

        slow.send.side_effect = blocked
        gateway.clients.update((slow, fast))
        for payload in ('one', 'two', 'three'):
            gateway._publish_state(payload)
            await gateway._state_writers[fast]
        assert [call.args[0] for call in fast.send.await_args_list] == ['one', 'two', 'three']
        slow.send.assert_awaited_once_with('one')
        release.set()
        await gateway._state_writers[slow]
        gateway._publish_state('four')
        await asyncio.gather(*gateway._state_writers.values())
        assert [call.args[0] for call in slow.send.await_args_list] == ['one', 'four']
        assert not gateway._state_writers

    asyncio.run(check())


def test_pretension_uses_physical_drum_radii_for_both_wrist_layouts():
    state = RobotState()
    state.hardware.motor_amps_per_count = 33.0 / 2048
    assert "drums" not in robot_state_payload(state)["torque"]
    state.hardware.cable_drum_radii_mm = [16.25, 16.25, 16.25, 14.0, 15.0, 12.25, 17.25]
    drums = robot_state_payload(state)["torque"]["drums"]
    assert drums[3] == {"joint": 4, "motor_id": 4, "radii_mm": [14.0]}
    state.hardware.swap_wrist_channels = True
    drums = robot_state_payload(state)["torque"]["drums"]
    assert drums[3] == {"joint": 4, "motor_id": 5, "radii_mm": [15.0]}
    assert drums[4] == {"joint": 5, "motor_id": 4, "radii_mm": [14.0]}
    assert drums[5] == {"joint": 6, "motor_id": 6, "radii_mm": [12.25, 17.25]}


def test_state_payload_separates_joint_and_motor_enabled_fields():
    state = RobotState()
    state.state = RobotState.DISABLED
    state.state_name = "DISABLED"
    state.hardware.stamp.sec = 10
    state.hardware.joint_names = [
        "joint_01", "joint_02", "joint_04", "joint_05", "joint_06", "joint_09"
    ]
    state.hardware.positions = [0.0] * 6
    state.hardware.velocities = [0.0] * 6
    state.hardware.enabled = [True, False, False, False, False, False]
    state.hardware.errors = [False] * 6
    state.hardware.moving = [False] * 6
    state.hardware.fresh = [True] * 6
    state.hardware.error_codes = [0] * 6
    state.hardware.ages_sec = [0.1] * 6
    state.hardware.motor_ids = [1, 2, 3, 4, 5, 6]
    state.hardware.motor_enabled = [True, False, True, True, True, True]
    state.hardware.motor_errors = [False] * 6
    state.hardware.motor_moving = [False] * 6
    state.hardware.motor_fresh = [True] * 6
    state.hardware.motor_error_codes = [0] * 6
    state.hardware.motor_ages_sec = [0.2] * 6
    state.hardware.calibrated = True
    state.hardware.kinematics_valid = True
    state.hardware.control_permitted = False
    state.hardware.calibration_id = "test-calibration"
    state.hardware.raw_protocol_positions_deg = [1.0] * 6
    state.hardware.raw_output_positions_rad = [0.1] * 6
    state.hardware.software_output_offsets_rad = [0.2] * 6
    state.hardware.model_output_positions_rad = [0.3] * 6
    state.hardware.kinematics_error_code = "NONE"
    state.hardware.kinematics_error_axis = 0
    state.hardware.kinematics_error_value = 0.0
    state.hardware.kinematics_error_message = ""

    gateway = object.__new__(WebSocketGateway)
    gateway.bridge = _Bridge(state)
    gateway.counter = itertools.count(1)
    gateway._pose = lambda: {"x": None, "y": None, "z": None,
                             "roll": None, "pitch": None, "yaw": None}

    payload = json.loads(gateway._state_message())
    assert payload["enabled"] == state.hardware.enabled
    assert payload["joint_enabled"] == state.hardware.enabled
    assert payload["motor_ids"] == [1, 2, 3, 4, 5, 6]
    assert payload["motor_enabled"] == [True, False, True, True, True, True]
    assert payload["motor_fresh"] == [True] * 6
    assert payload["motor_error_codes"] == [0] * 6
    assert payload["motor_ages_sec"] == [0.2] * 6
    assert payload["all_enabled"] is False
    assert payload["calibrated"] is True
    assert payload["kinematics_valid"] is True
    assert payload["control_permitted"] is False
    assert payload["calibration_id"] == "test-calibration"
    assert payload["raw_protocol_positions_deg"] == [1.0] * 6
    assert payload["model_output_positions_rad"] == [0.3] * 6
    assert payload["kinematics_error"]["code"] == "NONE"


def test_cable_profile_follows_live_controller_even_with_same_calibration():
    state = RobotState(controller_instance_id="one", cable_model_name="measured.yaml",
                       j2_compensation_enabled=True, backlash_compensation_enabled=True)
    state.hardware.calibration_id = "same"
    first = robot_state_payload(state)
    assert first["cable_profile"] == {"name": "measured.yaml", "j2": True, "backlash": True}
    state.controller_instance_id = "two"
    state.j2_compensation_enabled = False
    assert robot_state_payload(state)["cable_profile"]["j2"] is False
    assert first["cable_profile"]["j2"] is True
    state.cable_model_name = ""
    assert robot_state_payload(state)["cable_profile"] is None
    assert robot_state_payload(None)["cable_profile"] is None


def test_nonfinite_feedback_is_valid_browser_json():
    state = RobotState()
    state.hardware.positions = [float("nan")]
    state.hardware.motor_ages_sec = [float("inf")]
    gateway = WebSocketGateway(_Bridge(state))
    gateway._pose = lambda: {"x": float("nan")}
    payload = gateway._state_message()
    def reject_constant(value):
        raise AssertionError(value)
    data = json.loads(payload, parse_constant=reject_constant)
    assert data["current_joint_angles"] == [None]
    assert data["motor_ages_sec"] == [None]
    assert data["pose"]["x"] is None


def test_stale_ros_state_is_unavailable():
    import threading
    import time
    from pi_arm_websocket.gateway import RosBridge
    bridge = object.__new__(RosBridge)
    bridge._state_lock = threading.Lock()
    bridge._state = RobotState()
    bridge.state_timeout = 1.0
    bridge._state_received_at = time.monotonic()
    assert bridge.state_snapshot() is bridge._state
    bridge._state_received_at -= 2.0
    assert bridge.state_snapshot() is None


def test_disconnected_payload_does_not_show_cached_pose():
    gateway = WebSocketGateway(_Bridge(None))
    gateway._pose = lambda: {"x": 100.0}
    payload = json.loads(gateway._state_message())
    assert payload["control_permitted"] is False
    assert payload["pose"] == {}


def test_arrival_target_error_and_status_are_exposed_in_degrees():
    import math
    state = RobotState()
    state.task.arrival_state = "not_reached"
    state.task.joint_names = ["joint_01"]
    state.task.target_positions = [math.radians(10)]
    state.task.position_errors = [math.radians(1)]
    state.task.goal_position_tolerance = math.radians(.2)
    gateway = WebSocketGateway(_Bridge(state))
    gateway._pose = lambda: {}
    task = json.loads(gateway._state_message())["task"]
    assert task["arrival_state"] == "not_reached"
    assert task["target_joint_angles_deg"] == [10.0]
    assert task["error_joint_angles_deg"] == [1.0]
    assert math.isclose(task["goal_tolerance_deg"], .2)
