"""程序执行服务的 ROS 适配器。"""

import asyncio
from copy import deepcopy
import json
import math
from pathlib import Path
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.time import Time
from pi_arm_interfaces.msg import ExecutionState, RobotState, TaskState
from pi_arm_interfaces.srv import ControlSession, ExecutionCommand, StopMotion
from pi_arm_websocket.commands import CommandGateway
from pi_arm_websocket.frames import multiply, quaternion, pose_record
from pi_arm_websocket.motion_limits import DEFAULT_ANGULAR_SPEED_DEG_S
from pi_arm_websocket.points import check_point_units
from pi_arm_websocket.protocol import Request
from pi_arm_websocket.ros_bridge import RosBridge
from pi_arm_websocket.state_payload import robot_state_payload, json_safe

from .engine import Engine, ExecutionError
from .plan import JOINT_STEPS, joint_command, validate_motion
from .store import Store, encode

DEFAULT_MOVEL_PARAMS = dict(linear_vel=20.0, linear_acc=20.0, angular_vel=4.0, angular_acc=5.0)


class Adapter:
    def __init__(self, bridge):
        self.bridge = bridge
        self.hardware_type = bridge.hardware_type
        self.commands = CommandGateway(bridge)

    async def lease(self, operation, token, name=""):
        result = await self.bridge.call_service(
            "control_session", ControlSession.Request(operation=operation, token=token, name=name)
        )
        return dict(token=result.token, controller_instance_id=result.controller_instance_id)

    async def check(self, instance, *, stationary=False):
        state = self.bridge.state_snapshot()
        self._validate_state(state, instance, stationary=stationary)
        return state

    @staticmethod
    def _validate_state(state, instance, *, stationary=False):
        if state is None or state.controller_instance_id != instance:
            raise ExecutionError(3104, "控制器已重启或状态已过期")
        hardware = state.hardware
        if state.state == state.DISCONNECTED or not hardware.connected:
            raise ExecutionError(2001, "硬件反馈已中断")
        if state.hold_error:
            raise ExecutionError(2001, f"保持异常：{state.hold_error}")
        if (state.state == state.RUNNING and hardware.rejected_motion_lease and
                hardware.rejected_motion_lease == state.task.task_id):
            raise ExecutionError(3001, hardware.diagnostic or "驱动拒绝了本次轨迹采样")
        if state.state not in (state.READY, state.RUNNING) or not hardware.control_permitted:
            reason = hardware.diagnostic or state.state_name
            raise ExecutionError(2001, f"当前硬件状态不允许运行（{reason}）")
        if (
            len(state.hardware.fresh) != 6
            or not all(state.hardware.fresh)
            or len(state.hardware.motor_fresh) != 6
            or not all(state.hardware.motor_fresh)
        ):
            raise ExecutionError(2001, "六轴反馈已过期")
        if len(hardware.motor_moving) != 6 or len(hardware.moving) != 6:
            raise ExecutionError(2001, "六轴运动状态不完整")
        if stationary and state.state != state.READY:
            raise ExecutionError(2001, "控制器尚未就绪")

    @staticmethod
    def _verify_arrival(task, task_id):
        if not task_id or task.task_id != task_id or task.status != task.SUCCEEDED or task.arrival_state != "reached":
            raise ExecutionError(3104, "运动任务编号或到位状态与本次任务不符")

    async def wait_ready(self, instance, task_id):
        state = await self.check(instance)
        if task_id:
            self._verify_arrival(state.task, task_id)
        elif state.task.status == state.task.RUNNING:
            raise ExecutionError(3104, "等待期间出现了新的运动任务")
        return state.state == state.READY

    async def stop(self):
        before = self.bridge.state_snapshot()
        reply = await self.bridge.call_service("stop_motion", StopMotion.Request())
        # 硬件和执行服务共用 ROS 时间。只用这次应答以后采集的反馈核验停止。
        cutoff = self.bridge.get_clock().now().nanoseconds
        deadline = time.monotonic() + 5.0
        reason = "未收到本次停止后的硬件反馈"
        while time.monotonic() < deadline:
            state = self.bridge.state_snapshot()
            if state and before and state.controller_instance_id != before.controller_instance_id:
                raise ExecutionError(3006, "核验停止期间控制器已重启")
            stamp = Time.from_msg(state.hardware.stamp).nanoseconds if state else None
            if stamp is not None and stamp > cutoff:
                hardware = state.hardware
                cutoff = stamp
                if not hardware.connected:
                    reason = "硬件连接已断开"
                elif len(hardware.motor_fresh) != 6 or len(hardware.motor_moving) != 6:
                    reason = "六轴反馈不完整"
                elif not all(hardware.motor_fresh):
                    ids = [str(i) for i, fresh in zip(hardware.motor_ids, hardware.motor_fresh) if not fresh]
                    reason = "电机反馈过期" + ("，CAN " + ", ".join(ids) if ids else "")
                elif hardware.motion_stop_failed:
                    reason = hardware.diagnostic or "驱动报告停止未确认"
                elif hardware.motion_stop_pending:
                    reason = "驱动仍在等待停止确认"
                elif any(hardware.motor_moving):
                    ids = [str(i) for i, moving in zip(hardware.motor_ids, hardware.motor_moving) if moving]
                    reason = "电机仍在运动" + ("，CAN " + ", ".join(ids) if ids else "")
                elif state.task.status == state.task.RUNNING:
                    reason = "运动任务仍在退出"
                else:
                    return reply.message
            await asyncio.sleep(0.02)
        raise ExecutionError(3006, f"停止核验超时：{reason}")

    async def move(self, command, params, token):
        self.bridge.control_token = token
        result = await self.commands.dispatch(Request(0, command, params))
        return result["task_id"]

    async def result(self, task_id, instance):
        future = self.bridge.task_results[task_id]
        while not future.done():
            await self.check(instance)
            await asyncio.sleep(0.02)
        response = future.result()
        result = response.result
        deadline = time.monotonic() + 2.0
        while True:
            state = self.bridge.state_snapshot()
            if state and state.controller_instance_id != instance:
                raise ExecutionError(3104, "控制器终态无法核对")
            if state and state.task.task_id == task_id and state.task.status in (2, 3, 4):
                break
            if time.monotonic() >= deadline:
                raise ExecutionError(3104, "未收到对应任务的最终反馈")
            await asyncio.sleep(0.02)
        # Action 的取消可能携带 success=true，只有 SUCCEEDED 状态才允许推进。
        status = (
            "SUCCEEDED"
            if response.status == 4 and result.success
            else "CANCELED"
            if response.status == 5
            else "FAILED"
        )
        if status == "SUCCEEDED":
            self._validate_state(state, instance)
            self._verify_arrival(state.task, task_id)
        sample = robot_state_payload(state)
        return dict(status=status, code=int(result.code), message=result.message, sample=json_safe(sample))

    async def sample(self, instance, task_id):
        # 在同一帧上核对归属和测量值，避免把较新的任务记到本轮测点。
        state = await self.check(instance, stationary=True)
        self._verify_arrival(state.task, task_id)
        frames = self.bridge.frame_model.feedback(state.hardware)
        if not frames["valid"]:
            raise ExecutionError(2001, "采样时末端反馈无效")
        payload = robot_state_payload(state)
        target, current = payload["task"]["target_joint_angles_deg"], payload["current_joint_angles"]
        return dict(
            calibration_id=state.hardware.calibration_id,
            model_id=frames["model_id"],
            joint_angles_deg=current,
            pose_mm_deg=frames["tool"]["position_mm"] + frames["tool"]["rpy_deg"],
            raw_protocol_positions_deg=payload["raw_protocol_positions_deg"],
            target_joint_angles_deg=target,
            sampled_error_joint_angles_deg=[a - b for a, b in zip(target, current)],
            verification_error_joint_angles_deg=payload["task"]["error_joint_angles_deg"],
            goal_tolerance_deg=payload["task"]["goal_tolerance_deg"],
            arrival_state=state.task.arrival_state,
        )

    def point(self, identifier, catalog):
        matches = [p for p in catalog["points"] if p["id"] == identifier or p["name"] == identifier]
        if len(matches) != 1:
            raise ValueError("点位不存在或名称不唯一")
        point = matches[0]
        check_point_units(point)
        if point.get("hardware_type") != self.bridge.hardware_type:
            raise ValueError("实机与模拟点位不能混用")
        if point.get("joint_names") != self.bridge.frame_model.names:
            raise ValueError("点位的关节顺序不匹配")
        return point

    def python_feedback(self):
        """一次取同一帧。关节按模型顺序，电流和估算输出轴力矩按 CAN ID。"""
        state = self.bridge.state_snapshot()
        if not state or not state.hardware.connected:
            return {}
        hw = state.hardware
        values = {}
        if self.bridge.frame_model.feedback(hw)["valid"]:
            for joint, radians in enumerate(hw.positions, 1):
                values["angle", joint] = math.degrees(radians)
        scale = hw.motor_amps_per_count
        if not math.isfinite(scale) or scale <= 0:
            return values
        for i, can in enumerate(hw.motor_ids):
            if (i >= min(len(hw.motor_fresh), len(hw.motor_iq_raw), len(hw.motor_errors))
                    or not hw.motor_fresh[i] or hw.motor_errors[i] or abs(hw.motor_iq_raw[i]) > 2048):
                continue
            amps = hw.motor_iq_raw[i] * scale
            values["current", can] = amps
            if (i < len(hw.motor_nm_per_amp) and math.isfinite(hw.motor_nm_per_amp[i])
                    and hw.motor_nm_per_amp[i] > 0):
                values["torque", can] = amps * hw.motor_nm_per_amp[i]
        return values

    async def freeze(self, steps):
        catalog = await asyncio.to_thread(self.bridge.points.list)
        output = []
        # 推算可预见的目标，仅用于校验。MoveL 后须等实际关节反馈，不能沿用旧姿态。
        predicted, origin = [None] * 6, None
        if any(row["type"] in JOINT_STEPS for row in steps):
            state = self.bridge.state_snapshot()
            if state and self.bridge.frame_model.feedback(state.hardware)["valid"]:
                predicted = list(map(math.degrees, state.hardware.positions))
        for index, row in enumerate(deepcopy(steps), 1):
            if row.get("point_id"):
                point = self.point(row["point_id"], catalog)
                params = dict(row.get("params") or {})
                self.point_target(row["type"], params, point)
                row.update(params=params, point_snapshot=deepcopy(point))
            if row["type"] != "wait":
                try:
                    row["params"].setdefault("output_speed_limit", DEFAULT_ANGULAR_SPEED_DEG_S)
                    kind, p = row["type"], row["params"]
                    if kind in JOINT_STEPS:
                        axis = p["joint_id"] - 1
                        if kind != "joint_sweep" or row["sweep_step"] == 1:
                            origin = predicted[axis]
                        if kind == "joint_absolute" or origin is not None:
                            target = joint_command(row, origin, self.check_joint_targets)["target_angle"]
                            row["preview_deg"] = predicted[axis] = target
                    else:
                        validate_motion(kind, p)
                        self.check_joint_targets(kind, p)
                        if kind in ("move", "movej"):
                            predicted = list(p["targets" if kind == "move" else "target"])
                        elif kind == "movel":
                            predicted = [None] * 6
                except ValueError as error:
                    raise ValueError(f"步骤 {index}：{error}") from error
            output.append(row)
        return output

    def check_joint_targets(self, command, params):
        model = self.bridge.frame_model
        if command == "motor_move":
            model.joint_target_deg(model.names[params["joint_id"] - 1], params["target_angle"])
        elif command in ("move", "movej", "movejs"):
            if command == "movej":
                model.check_movej_acceleration(params["acc"])
            rows = params["targets"] if command == "movejs" else [
                params["target" if command == "movej" else "targets"]]
            for index, row in enumerate(rows, 1):
                try:
                    for name, angle in zip(model.names, row):
                        model.joint_target_deg(name, angle)
                except ValueError as error:
                    if command == "movejs":
                        raise ValueError(f"轨迹点 {index}：{error}") from error
                    raise

    @staticmethod
    def point_target(command, params, point):
        expected = "cartesian" if command == "movel" else "joint"
        if point["kind"] != expected:
            raise ValueError("点位类型与运动方式不匹配")
        params["targets" if command == "move" else "target"] = list(point["values"])
        defaults = (
            dict(max_speed=DEFAULT_ANGULAR_SPEED_DEG_S)
            if command == "move"
            else dict(vel=DEFAULT_ANGULAR_SPEED_DEG_S, acc=5.0)
            if command == "movej"
            else DEFAULT_MOVEL_PARAMS
        )
        for key, value in defaults.items():
            params.setdefault(key, value)

    def _step_feedback(self):
        state = self.bridge.state_snapshot()
        hardware = state.hardware if state else None
        frames = self.bridge.frame_model.feedback(hardware)
        if not frames["valid"]:
            raise ExecutionError(2001, "步进未发送，等待六轴反馈更新并确认静止")
        if state.hold_error or hardware.motion_stop_failed or hardware.motion_stop_pending:
            raise ExecutionError(2001, state.hold_error or "步进未发送，停止尚未确认")
        if state.task.status == TaskState.RUNNING:
            raise ExecutionError(2001, "步进未发送，上一项运动尚未结束")
        if len(hardware.moving) != 6 or len(hardware.motor_moving) != 6:
            raise ExecutionError(2001, "步进未发送，六轴运动反馈不完整")
        # 同一帧 READY + 已到位才代表 manager 的连续保持窗口已通过。
        # 首次准入没有到位记录，仍要求原始运动标志全部清除。
        reached = (state.task.task_id > 0 and state.task.status == TaskState.SUCCEEDED
                   and state.task.arrival_state == "reached")
        if (state.state != RobotState.READY or not hardware.control_permitted or
                (not reached and (any(hardware.moving) or any(hardware.motor_moving)))):
            raise ExecutionError(2001, "步进未发送，等待控制器确认静止并就绪")
        return hardware, frames

    def joint_position_deg(self, joint_id):
        hardware, _ = self._step_feedback()
        return math.degrees(hardware.positions[joint_id - 1])

    async def resolve(self, command, params):
        params = deepcopy(params)
        point = None
        params.pop("request_id", None)
        params.pop("session_id", None)
        if command == "wait":
            return dict(type="wait", seconds=params["seconds"])
        params.setdefault("output_speed_limit", DEFAULT_ANGULAR_SPEED_DEG_S)
        if command == "move_preset":
            state = self.bridge.state_snapshot()
            preset = self.bridge.presets.status(self.bridge, state)[params.pop("preset")]
            if not preset["available"]:
                raise ValueError(preset["reason"])
            command = "move"
            params["targets"] = list(preset["target_joint_angles_deg"])
            params.setdefault("max_speed", DEFAULT_ANGULAR_SPEED_DEG_S)
        if command == "motor_move":
            state = self.bridge.state_snapshot()
            frames = self.bridge.frame_model.feedback(state.hardware if state else None)
            if not frames["valid"]:
                raise ExecutionError(2001, "反馈无效，无法生成关节目标")
            params.setdefault("max_speed", DEFAULT_ANGULAR_SPEED_DEG_S)
        if command == "move_to_point":
            catalog = await asyncio.to_thread(self.bridge.points.list)
            point = self.point(params.pop("point"), catalog)
            command = params.pop("motion")
            self.point_target(command, params, point)
        if command == "step_move":
            hardware, frames = self._step_feedback()
            space, axis, delta = params.pop("space"), params.pop("axis"), params.pop("delta")
            if space == "joint":
                command = "motor_move"
                params.update(joint_id=axis + 1, target_angle=math.degrees(hardware.positions[axis]) + delta)
                params.setdefault("max_speed", DEFAULT_ANGULAR_SPEED_DEG_S)
            else:
                tool = frames["tool"]
                position, rotation = list(tool["position_mm"]), list(tool["quaternion_xyzw"])
                if space == "position":
                    position[axis] += delta
                else:
                    rpy = [0.0, 0.0, 0.0]
                    rpy[axis] = math.radians(delta)
                    rotation = multiply(quaternion(rpy), rotation)
                pose = pose_record("tool0", [v / 1000 for v in position], rotation)
                command = "movel"
                params.update(target=position + pose["rpy_deg"])
                for key, value in DEFAULT_MOVEL_PARAMS.items():
                    params.setdefault(key, value)
        validate_motion(command, params)
        self.check_joint_targets(command, params)
        result = dict(type=command, params=params)
        if point is not None:
            result["point_snapshot"] = deepcopy(point)
        return result


class ExecutionNode(RosBridge):
    def __init__(self, loop):
        super().__init__("pi_arm_execution", connect_execution=False)
        self.declare_parameter("execution_file", "")
        filename = str(self.get_parameter("execution_file").value) or str(
            Path.home() / ".local/share/pi_arm" / f"execution-{self.hardware_type}.sqlite3"
        )
        self.store = Store(filename)
        self.engine = Engine(Adapter(self), self.store)
        self.loop = loop
        self.create_service(
            ExecutionCommand,
            "/pi_arm/execution/command",
            self.handle_command,
            callback_group=ReentrantCallbackGroup(),
        )
        self.publisher = self.create_publisher(ExecutionState, "/pi_arm/execution/state", 10)

    def handle_command(self, request, response):
        try:
            params = json.loads(request.params_json or "{}")
            if not isinstance(params, dict):
                raise ValueError("params 必须是对象")
            result = asyncio.run_coroutine_threadsafe(
                self.engine.command(request.command, params, request.connection_id), self.loop
            ).result(timeout=30.0)
            response.success, response.data_json = True, encode(result)
        except Exception as error:
            response.success = False
            response.code = getattr(error, "code", 1004 if isinstance(error, ValueError) else 2002)
            response.message = str(error)
        return response

    async def run(self):
        while rclpy.ok():
            doc = self.engine.state()
            message = ExecutionState()
            message.stamp = self.get_clock().now().to_msg()
            for key in message.get_fields_and_field_types():
                if key in doc:
                    setattr(message, key, doc[key])
            self.publisher.publish(message)
            await asyncio.sleep(0.1)


async def serve():
    node = ExecutionNode(asyncio.get_running_loop())
    executor = rclpy.executors.MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        await node.run()
    finally:
        await node.engine.close()
        executor.shutdown()
        thread.join(timeout=2)
        node.store.close()
        node.destroy_node()


def main():
    rclpy.init()
    try:
        asyncio.run(serve())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()
