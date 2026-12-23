import asyncio
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest
from ament_index_python.packages import get_package_share_directory
from pi_arm_interfaces.msg import RobotState, TaskState
from pi_arm_tasks.execution.engine import ExecutionError
from pi_arm_tasks.execution.node import Adapter
from pi_arm_tasks.execution.plan import validate_program
from pi_arm_websocket.frames import FrameModel


@pytest.fixture
def motion():
    names = ["joint_01", "joint_02", "joint_04", "joint_05", "joint_06", "joint_09"]
    urdf = Path(get_package_share_directory("pi_arm_description")) / "urdf/pi_arm.urdf.xacro"
    limits = Path(get_package_share_directory("pi_arm_moveit_config")) / "config/joint_limits.yaml"
    model = FrameModel(urdf, names, limits)
    feedback = SimpleNamespace(
        connected=True, control_permitted=True, kinematics_valid=True, joint_names=names, fresh=[True] * 6,
        motor_fresh=[True] * 6, motor_moving=[False] * 6, moving=[False] * 6,
        motion_stop_failed=False, motion_stop_pending=False,
        positions=list(map(math.radians, [1, 100.69901042, -172.20071944, 0, 0, 0])),
    )
    state = SimpleNamespace(hardware=feedback, task=TaskState(), state=RobotState.READY, hold_error="")
    bridge = SimpleNamespace(hardware_type="mock", read_only=False, commissioning=False,
                             frame_model=model, state_snapshot=lambda: state, send_goal=AsyncMock(return_value=42))
    return Adapter(bridge), feedback


def test_python_feedback_uses_joint_order_and_motor_ids(motion):
    adapter, hw = motion
    hw.motor_ids = [1, 2, 3, 5, 4, 6]
    hw.motor_iq_raw = [0, 0, 0, 80, -30, 0]
    hw.motor_amps_per_count = .002
    hw.motor_nm_per_amp = [1, 1, 1, .95, .96, 1]
    hw.motor_errors = [False] * 6
    data = adapter.python_feedback()
    assert data["angle", 3] == pytest.approx(-172.20071944)
    assert data["current", 4] == pytest.approx(-.06)
    assert data["torque", 5] == pytest.approx(.152)
    hw.motor_fresh[3] = False
    data = adapter.python_feedback()
    assert ("current", 5) not in data and ("angle", 3) not in data
    hw.connected = False
    assert not adapter.python_feedback()


@pytest.mark.parametrize("command,params,speed", [
    ("step_move", dict(space="joint", axis=1, delta=-1), 20),
    ("step_move", dict(space="joint", axis=1, delta=-1, max_speed=3, output_speed_limit=4), 3),
    ("motor_move", dict(joint_id=2, target_angle=99.69901042), 20),
])
def test_joint_command_sends_only_selected_axis(motion, command, params, speed):
    adapter, feedback = motion
    resolved = asyncio.run(adapter.resolve(command, params))
    assert resolved["type"] == "motor_move"
    output_speed = params.get("output_speed_limit", 20)
    assert resolved["params"] == pytest.approx(dict(
        joint_id=2, target_angle=99.69901042, max_speed=speed, output_speed_limit=output_speed))
    feedback.positions[1] = 0.0  # A later sample cannot change an accepted step.
    task_id = asyncio.run(adapter.move(resolved["type"], resolved["params"], "test-session"))
    channel, goal = adapter.bridge.send_goal.await_args.args
    assert task_id == 42 and channel == "direct"
    assert list(goal.joint_names) == ["joint_02"]
    assert list(goal.positions) == pytest.approx([math.radians(99.69901042)])
    assert goal.max_velocity == pytest.approx(math.radians(speed)) and not goal.output_space
    assert goal.max_output_velocity == pytest.approx(math.radians(output_speed))
    assert math.degrees(feedback.positions[2]) == pytest.approx(-172.20071944)


def test_program_joint_preview_uses_prior_steps_and_total_angles(motion):
    adapter, feedback = motion
    adapter.bridge.points = SimpleNamespace(list=lambda: {"points": []})
    rows = [
        dict(type="joint_absolute", params=dict(joint_id=3, target_angle=-10)),
        dict(type="joint_relative", params=dict(joint_id=3, delta=2)),
        dict(type="joint_sweep", params=dict(joint_id=3, delta=2, count=3, cycles=2)),
        dict(type="joint_relative", params=dict(joint_id=3, delta=-1)),
    ]
    frozen = asyncio.run(adapter.freeze(validate_program(dict(name="j3", steps=rows))))
    assert [r["preview_deg"] for r in frozen] == [-10, -8] + [-6, -4, -2, -4, -6, -8]*2 + [-9]
    assert adapter.joint_position_deg(3) == pytest.approx(-172.20071944)
    feedback.motor_fresh[1] = False
    with pytest.raises(ExecutionError):
        adapter.joint_position_deg(3)
    adapter.bridge.send_goal.assert_not_awaited()


def test_sweep_preflight_checks_endpoint_and_resets_after_movel(motion):
    adapter, feedback = motion
    adapter.bridge.points = SimpleNamespace(list=lambda: {"points": []})
    row = dict(type="joint_sweep", params=dict(joint_id=2, delta=0.5, count=3))
    doc = dict(name="J2", steps=[row])
    with pytest.raises(ValueError, match="步骤 1.*J2"):
        asyncio.run(adapter.freeze(validate_program(doc)))
    doc["steps"].insert(0, dict(type="movel", params=dict(target=[0]*6, linear_vel=2,
                                 linear_acc=2, angular_vel=2, angular_acc=2)))
    frozen = asyncio.run(adapter.freeze(validate_program(doc)))
    assert len(frozen) == 7 and all("preview_deg" not in step for step in frozen[1:])
    adapter.bridge.send_goal.assert_not_awaited()


@pytest.mark.parametrize("field,value", [("fresh", False), ("motor_moving", True)])
def test_step_requires_fresh_stationary_feedback(motion, field, value):
    adapter, feedback = motion
    getattr(feedback, field)[2] = value
    with pytest.raises(ExecutionError, match="静止"):
        asyncio.run(adapter.resolve("step_move", dict(space="joint", axis=1, delta=-1)))
    adapter.bridge.send_goal.assert_not_awaited()


@pytest.mark.parametrize("space", ["joint", "position", "orientation"])
def test_followup_step_uses_verified_arrival_with_raw_flags(motion, space):
    adapter, feedback = motion
    state = adapter.bridge.state_snapshot()
    state.task = TaskState(task_id=9, status=TaskState.SUCCEEDED, arrival_state="reached")
    feedback.moving[2] = feedback.motor_moving[2] = True
    params = dict(space=space, axis=1, delta=-0.1)
    step = asyncio.run(adapter.resolve("step_move", params))
    assert step["type"] == ("motor_move" if space == "joint" else "movel")
    assert feedback.moving[2] and feedback.motor_moving[2]
    for obj, field, value in (
        (state, "state", RobotState.RUNNING), (state, "hold_error", "drift"),
        (state.task, "arrival_state", "not_reached"), (state.task, "status", TaskState.RUNNING),
        (feedback, "control_permitted", False), (feedback, "motion_stop_pending", True),
        (feedback, "motion_stop_failed", True), (feedback, "motor_fresh", [False] * 6),
        (feedback, "moving", []),
    ):
        old = getattr(obj, field)
        setattr(obj, field, value)
        with pytest.raises(ExecutionError):
            asyncio.run(adapter.resolve("step_move", params))
        setattr(obj, field, old)
    adapter.bridge.send_goal.assert_not_awaited()


@pytest.mark.parametrize("sign", [-1, 1])
def test_nominal_endpoints_and_late_program_step(motion, sign):
    adapter, feedback = motion
    endpoints = [sign * n for n in (181, 101.7, 172.2, 61, 121, 181)]
    params = dict(targets=endpoints.copy(), max_speed=2.0)
    resolved = asyncio.run(adapter.resolve("move", params))
    assert resolved["params"]["targets"] == endpoints
    invalid = dict(targets=endpoints.copy(), max_speed=2.0)
    invalid["targets"][4] += sign * 0.001
    rows = [dict(type="move", params=params), dict(type="move", params=invalid)]
    adapter.bridge.points = SimpleNamespace(list=lambda: {"points": []})
    with pytest.raises(ValueError, match="步骤 2.*J5"):
        asyncio.run(adapter.freeze(rows))
    rows[1] = dict(type="movej", params=dict(target=[0]*6, acc=20.001, vel=2))
    with pytest.raises(ValueError, match="步骤 2.*MoveJ 加速度"):
        asyncio.run(adapter.freeze(rows))
    feedback.positions[4] = math.radians(sign * 120.5)
    with pytest.raises(ValueError, match="J5"):
        asyncio.run(adapter.resolve("step_move", dict(space="joint", axis=4, delta=sign)))
    inside = asyncio.run(adapter.resolve("step_move", dict(space="joint", axis=4, delta=-sign)))
    assert inside["params"]["target_angle"] == pytest.approx(sign * 119.5)
    adapter.bridge.send_goal.assert_not_awaited()


def test_saved_targets_follow_current_model_without_changing_source(motion):
    adapter, feedback = motion
    feedback.calibration_id = "current"
    joint = dict(id="a", name="A", kind="joint", units="deg", values=[1, 2, 3, 4, 5, 6],
                 hardware_type="mock", joint_names=adapter.bridge.frame_model.names,
                 model_id="old-model", calibration_id="old-calibration")
    pose = dict(joint, id="b", name="B", kind="cartesian", units="mm,deg",
                values=[100, 200, 500, 0, 0, 0])
    catalog = {"points": [joint, pose]}
    adapter.bridge.points = SimpleNamespace(list=lambda: catalog)
    rows = [dict(type="move", point_id="a"), dict(type="movel", point_id="b")]
    frozen = asyncio.run(adapter.freeze(rows))
    sdk = asyncio.run(adapter.resolve("move_to_point", dict(point="A", motion="movej")))
    assert frozen[0]["params"]["targets"] == sdk["params"]["target"] == joint["values"]
    assert frozen[0]["params"]["max_speed"] == sdk["params"]["vel"] == 20
    assert frozen[1]["params"] == dict(target=pose["values"], linear_vel=20, linear_acc=20,
                                       angular_vel=4, angular_acc=5, output_speed_limit=20)
    assert sdk["point_snapshot"]["calibration_id"] == "old-calibration"
    assert frozen[0]["point_snapshot"]["model_id"] == "old-model"
    for override in (dict(hardware_type="real"), dict(joint_names=joint["joint_names"][::-1])):
        with pytest.raises(ValueError):
            adapter.point("a", {"points": [dict(joint, **override)]})
    joint["values"][4] = 122
    with pytest.raises(ValueError, match="J5"):
        asyncio.run(adapter.freeze(rows))
    assert frozen[0]["params"]["targets"][4] == 5
    adapter.bridge.send_goal.assert_not_awaited()
