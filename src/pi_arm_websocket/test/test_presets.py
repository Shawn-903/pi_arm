import asyncio
import json
import math
from pathlib import Path

import pytest
import yaml
from pi_arm_interfaces.msg import RobotState
from pi_arm_websocket.gateway import CommandGateway
from pi_arm_websocket.frames import FrameModel
from pi_arm_websocket.presets import JOINT_NAMES, PosePresets
from pi_arm_websocket.protocol import ProtocolError, parse_request


class Bridge:
    read_only = False
    commissioning = False
    hardware_type = "real"
    default_joint_names = JOINT_NAMES

    def __init__(self, presets):
        self.presets = presets
        self.frame_model = FrameModel(Path(__file__).resolve().parents[2] /
                                     "pi_arm_description/urdf/pi_arm.urdf.xacro", JOINT_NAMES)
        self.state = RobotState()
        self.state.state = RobotState.READY
        self.state.state_name = "READY"
        h = self.state.hardware
        h.joint_names = JOINT_NAMES
        h.calibrated = h.kinematics_valid = h.control_permitted = True
        h.calibration_id = "TEST-PACK"
        h.motor_fresh = h.motor_enabled = [True]*6
        h.motor_error_codes = [0]*6
        self.goals = []

    def state_snapshot(self):
        return self.state

    async def send_goal(self, action, goal):
        self.goals.append((action, goal))
        return 42


@pytest.fixture
def presets(tmp_path):
    path = tmp_path/'packing.yaml'
    path.write_text(yaml.safe_dump({'calibration': {
        'joint_names': JOINT_NAMES, 'calibration_id': 'TEST-PACK', 'approved': True,
        'packing_pose_joint_rad': [0, .15, -.3, 0, 0, .05],
    }}))
    return PosePresets(str(path))


@pytest.mark.parametrize("metadata", [
    {"schema_version": 3, "configuration_fingerprint": "previous-geometry"},
    {"schema_version": 4},
    {"schema_version": 5},
])
def test_packing_target_uses_joint_convention_after_radius_change(tmp_path, metadata):
    path = tmp_path / "zero.yaml"
    record = dict(metadata, joint_names=JOINT_NAMES, reference_joint_positions_rad=[0.0] * 6)
    path.write_text(yaml.safe_dump({"software_zero": record}))
    preset = PosePresets(str(path))
    assert preset.packing == [0.0, 100.7, -171.2, 0.0, 0.0, 0.0]
    bridge = Bridge(preset)
    assert preset.status(bridge, bridge.state)["packing"]["available"]
    record["joint_names"] = list(reversed(JOINT_NAMES))
    path.write_text(yaml.safe_dump({"software_zero": record}))
    assert PosePresets(str(path)).packing is None


def dispatch(bridge, preset, **extra):
    return asyncio.run(CommandGateway(bridge).dispatch(parse_request(json.dumps({
        'cmd': 'move_preset', 'params': {'preset': preset, **extra}}))))


@pytest.mark.parametrize('preset', ['packing', 'zero'])
@pytest.mark.parametrize('configured_speed', [5.0])
def test_presets_use_backend_joint_targets_and_default_speed(presets, preset, configured_speed, monkeypatch):
    # Check the configured speed and units, independently of an operator's local setting.
    monkeypatch.setattr('pi_arm_websocket.presets.PRESET_JOINT_SPEED_DEG_S', configured_speed)
    monkeypatch.setattr('pi_arm_websocket.commands.PRESET_JOINT_SPEED_DEG_S', configured_speed)
    bridge = Bridge(presets)
    result = dispatch(bridge, preset)
    assert result['task_id'] == 42
    action, goal = bridge.goals[0]
    assert action == 'direct' and goal.joint_names == JOINT_NAMES
    assert list(goal.positions) == pytest.approx([0, .15, -.6, 0, 0, .05] if preset == 'packing' else [0]*6)
    assert goal.max_velocity == pytest.approx(math.radians(configured_speed))
    assert result['joint_speed_deg_s'] == configured_speed
    assert presets.status(bridge, bridge.state)[preset]['joint_speed_deg_s'] == configured_speed


@pytest.mark.parametrize('condition', ['readonly', 'commissioning', 'unapproved', 'invalid_kinematics',
                                      'no_permission', 'stale', 'disabled', 'fault', 'stop_failed',
                                      'stop_pending', 'busy', 'wrong_order', 'no_state'])
def test_pose_gates_reject_before_action_submission(presets, condition):
    b = Bridge(presets)
    h = b.state.hardware
    if condition == 'readonly': b.read_only = True
    if condition == 'commissioning': b.commissioning = True
    if condition == 'unapproved': h.calibrated = False
    if condition == 'invalid_kinematics': h.kinematics_valid = False
    if condition == 'no_permission': h.control_permitted = False
    if condition == 'stale': h.motor_fresh = [True]*5+[False]
    if condition == 'disabled': h.motor_enabled = [True]*5+[False]
    if condition == 'fault': h.motor_error_codes = [1]+[0]*5
    if condition == 'stop_failed': h.motion_stop_failed = True
    if condition == 'stop_pending': h.motion_stop_pending = True
    if condition == 'busy': b.state.task.status = 1
    if condition == 'wrong_order': h.joint_names = list(reversed(JOINT_NAMES))
    if condition == 'no_state': b.state = None
    for preset in ('packing', 'zero'):
        with pytest.raises(ProtocolError): dispatch(b, preset)
    assert not b.goals


def test_packing_calibration_must_match_live_hardware(presets):
    b = Bridge(presets)
    b.state.hardware.calibration_id = 'DIFFERENT'
    with pytest.raises(ProtocolError, match='标定 ID'): dispatch(b, 'packing')
    assert not b.goals


def test_unknown_pose_or_client_target_override_rejected(presets):
    b = Bridge(presets)
    with pytest.raises(ProtocolError): dispatch(b, 'unknown')
    with pytest.raises(ProtocolError): dispatch(b, 'packing', targets=[0]*6)
    assert not b.goals


@pytest.mark.parametrize('data', [None, {}, {'calibration': {}}, {'calibration': {'joint_names': JOINT_NAMES,
                          'packing_pose_joint_rad': [float('nan')]*6}}])
def test_invalid_file_keeps_packing_disabled_without_crashing(tmp_path, data):
    p = tmp_path/'bad.yaml'; p.write_text(yaml.safe_dump(data))
    presets = PosePresets(str(p))
    b = Bridge(presets)
    assert not presets.status(b, b.state)['packing']['available']
    with pytest.raises(ProtocolError): dispatch(b, 'packing')


def test_unapproved_file_keeps_target_visible_but_disabled(tmp_path):
    p = tmp_path/'candidate.yaml'
    p.write_text(yaml.safe_dump({'calibration': {'joint_names': JOINT_NAMES,
        'calibration_id': 'TEST-PACK', 'approved': False, 'packing_pose_joint_rad': [0, .1, -.2, 0, 0, 0]}}))
    presets = PosePresets(str(p)); b = Bridge(presets)
    status = presets.status(b, b.state)['packing']
    assert status['target_joint_angles_deg'][1] == pytest.approx(math.degrees(.1))
    assert not status['available'] and '尚未确认' in status['reason']


@pytest.mark.parametrize('preset', ['packing', 'zero'])
@pytest.mark.parametrize('speed', [0.5, 5.0, 10.0, 20.0])
def test_preset_speed_is_adjustable_without_changing_target(presets, preset, speed):
    b = Bridge(presets)
    reply = dispatch(b, preset, max_speed=speed, output_speed_limit=10)
    assert b.goals[0][1].max_velocity == pytest.approx(math.radians(speed))
    assert b.goals[0][1].max_output_velocity == pytest.approx(math.radians(10))
    assert reply['joint_speed_deg_s'] == speed


@pytest.mark.parametrize('speed', [0, -1, 20.001, float('nan'), float('inf')])
def test_invalid_preset_speed_never_sends_motion(presets, speed):
    b = Bridge(presets)
    with pytest.raises(ProtocolError): dispatch(b, 'zero', max_speed=speed)
    assert not b.goals
