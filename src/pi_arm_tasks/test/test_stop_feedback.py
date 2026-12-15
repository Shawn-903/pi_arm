import asyncio
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest
from rclpy.time import Time
from pi_arm_interfaces.msg import RobotState
from pi_arm_tasks.execution import node
from pi_arm_websocket.protocol import ProtocolError


def sample(stamp, *, failed=False, pending=False):
    state = RobotState(controller_instance_id="controller")
    hardware = state.hardware
    hardware.stamp = Time(nanoseconds=stamp).to_msg()
    hardware.connected = True
    hardware.motor_ids = list(range(1, 7))
    hardware.motor_fresh = [True] * 6
    hardware.motor_moving = [False] * 6
    hardware.motion_stop_failed = failed
    hardware.motion_stop_pending = pending
    return state


def adapter(*frames):
    clock = SimpleNamespace(now=lambda: Time(nanoseconds=10))
    return node.Adapter(SimpleNamespace(
        hardware_type="mock", state_snapshot=Mock(side_effect=frames),
        get_clock=lambda: clock, call_service=AsyncMock(),
    ))


def test_stop_waits_for_its_own_clear_feedback():
    arm = adapter(sample(5, failed=True), sample(9), sample(10), sample(12, failed=True),
                  sample(11), sample(13, pending=True), sample(14))
    asyncio.run(arm.stop())
    assert arm.bridge.state_snapshot.call_count == 7
    arm.bridge.call_service.assert_awaited_once()


@pytest.mark.parametrize("old_success", [False, True])
def test_stop_keeps_unconfirmed_when_feedback_never_clears(monkeypatch, old_success):
    frame = sample(9 if old_success else 11)
    if not old_success:
        frame.hardware.motor_moving[3] = True
    ticks = iter([0, 1, 6])
    monkeypatch.setattr(node, "time", SimpleNamespace(monotonic=lambda: next(ticks)))
    arm = adapter(sample(5), frame)
    with pytest.raises(node.ExecutionError, match="未收到本次停止后的硬件反馈" if old_success else "CAN 4"):
        asyncio.run(arm.stop())


def test_stop_preserves_hardware_rejection():
    arm = adapter(sample(5))
    arm.bridge.call_service.side_effect = ProtocolError(2002, "CAN 6: missing A4 hold ACK")
    with pytest.raises(ProtocolError, match="CAN 6: missing A4 hold ACK"):
        asyncio.run(arm.stop())
    assert arm.bridge.state_snapshot.call_count == 1


def arrived():
    state = sample(20)
    state.state = state.READY
    state.task.task_id = 7
    state.task.status = state.task.SUCCEEDED
    state.task.arrival_state = "reached"
    state.hardware.control_permitted = True
    state.hardware.moving = [False] * 6
    state.hardware.fresh = [True] * 6
    return state


def test_ab_sampling_requires_same_controller_and_target():
    state = arrived()
    with pytest.raises(node.ExecutionError, match="控制器已重启"):
        asyncio.run(adapter(state).sample("previous-controller", 7))
    with pytest.raises(node.ExecutionError, match="运动任务编号"):
        asyncio.run(adapter(state).sample("controller", 6))


def test_completed_action_still_requires_fresh_terminal_feedback():
    state = arrived()
    state.hardware.motor_fresh[5] = False
    arm = adapter(state)
    response = SimpleNamespace(status=4, result=SimpleNamespace(success=True))
    arm.bridge.task_results = {7: SimpleNamespace(done=lambda: True, result=lambda: response)}
    with pytest.raises(node.ExecutionError, match="反馈已过期"):
        asyncio.run(arm.result(7, "controller"))
