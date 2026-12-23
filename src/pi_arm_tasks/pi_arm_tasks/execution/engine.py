"""独占执行会话。运动终态由适配器确认，数据库写入不占用停止入口。"""

import asyncio
from copy import deepcopy
import csv
import io
import time
from types import SimpleNamespace
import uuid

from pi_arm_websocket.joint_angles import program_archive

from .plan import JOINT_STEPS, MOTIONS, joint_command, number, validate_motion, validate_program
from .python_program import Script
from .store import utc_now, encode

TERMINAL = {"SUCCEEDED", "CANCELED", "FAILED", "INTERRUPTED"}


class ExecutionError(Exception):
    def __init__(self, code, message):
        super().__init__(message)
        self.code, self.message = code, message


class Engine:
    def __init__(self, adapter, store, *, heartbeat_timeout=3.0):
        self.adapter, self.store = adapter, store
        self.instance_id = uuid.uuid4().hex
        self.active = None
        self.closed_connections = set()
        self.stop_epoch = 0
        self.stop_unconfirmed = False
        self.idle_stop_task = None
        self.last = {}
        self.lock = asyncio.Lock()
        self.heartbeat_timeout = heartbeat_timeout
        self.store.interrupt_unfinished()

    def state(self):
        result = deepcopy(self.active.doc if self.active else self.last)
        return dict(result, service_instance_id=self.instance_id, stop_unconfirmed=self.stop_unconfirmed)

    async def db(self, method, *args):
        return await asyncio.to_thread(getattr(self.store, method), *deepcopy(args))

    async def prepare(self, document):
        if document.get("kind") != "python":
            return await self.adapter.freeze(validate_program(document)), None
        script = await asyncio.to_thread(Script, document)
        rows = await asyncio.to_thread(script.preview, self.adapter.python_feedback(),
                                       self.adapter.check_joint_targets)
        return rows, script

    def owned(self, params, connection, *, required=True):
        run = self.active
        if not run or run.doc["status"] in TERMINAL:
            raise ExecutionError(3101, "没有可控制的运行")
        if required and (
            run.doc["mode"] != "sdk"
            or params.get("session_id") != run.doc["session_id"]
            or connection != run.connection
        ):
            raise ExecutionError(3101, "控制会话无效，请重新创建会话")
        return run

    async def command(self, command, params, connection=""):
        if command == "execution_state":
            return self.state()
        if command == "session_heartbeat":
            run = self.owned(params, connection)
            if run.abort.is_set():
                raise ExecutionError(3101, "会话正在停止")
            run.heartbeat = time.monotonic()
            return self.state()
        if command == "connection_lost":
            self.closed_connections.add(connection)
            run = self.active
            if run and run.doc["mode"] == "sdk" and run.connection == connection:
                if run.token:
                    await self.stop(run, "脚本连接已断开", 3102)
                else:
                    run.abort.set()
            return {}
        if command == "task_cancel":
            run_id, step_id = params.get("run_id"), params.get("step_id")
            if not run_id or not step_id:
                raise ValueError("取消任务需要运行编号和步骤编号")
            run = self.active
            if run and run.doc["run_id"] == run_id and run.step and run.step["step_id"] == step_id:
                if run.step["status"] in TERMINAL:
                    return deepcopy(run.step)
                self.owned({"session_id": run_id}, connection)
                # 在同一事件循环中核对当前步骤并设置停止标志，然后才等待硬件。
                await self.stop(run, "用户取消任务")
                return deepcopy(run.doc)
            step = await self.db("get", "steps", step_id)
            if step["run_id"] != run_id or step["status"] not in TERMINAL:
                raise ExecutionError(3101, "该任务不是当前运行的活动步骤")
            return step
        if command in ("execution_stop", "execution_pause", "execution_resume"):
            run = self.active
            if not run:
                if command == "execution_stop":
                    identifier = params.get("run_id") or params.get("session_id")
                    if identifier:
                        if identifier not in (self.last.get("run_id"), self.last.get("session_id")):
                            raise ExecutionError(3101, "本次运行已经结束")
                        return self.state()
                    if self.idle_stop_task is None or self.idle_stop_task.done():
                        self.stop_epoch += 1
                        self.stop_unconfirmed = True
                        self.idle_stop_task = asyncio.create_task(self._stop_idle())
                    return await asyncio.shield(self.idle_stop_task)
                raise ExecutionError(3101, "没有可控制的运行")
            if params.get("session_id"):
                self.owned(params, connection)
            if params.get("run_id") and params["run_id"] != run.doc["run_id"]:
                raise ExecutionError(3101, "本次运行已经结束")
            if command == "execution_stop":
                await self.stop(run, "用户停止")
                return dict(deepcopy(run.doc), service_instance_id=self.instance_id)
            elif command == "execution_pause":
                if run.abort.is_set():
                    raise ExecutionError(3101, "本次运行已经停止")
                run.gate.clear()
                run.doc["status"] = "PAUSING" if run.step and run.step["type"] != "wait" else "PAUSED"
                await self.record(run)
            else:
                if run.abort.is_set():
                    raise ExecutionError(3101, "停止后不能继续")
                await self.adapter.check(
                    run.doc["controller_instance_id"], stationary=run.doc["phase"] == "wait"
                )
                await self.adapter.lease("renew", run.token)
                if run.abort.is_set():
                    raise ExecutionError(3101, "本次运行已经停止")
                run.doc["status"] = "RUNNING"
                await self.record(run)
                if not run.abort.is_set():
                    run.gate.set()
            return self.state()
        if command == "request_get":
            return dict(accepted=await self.db("request_get", params.get("request_id")))
        if command == "task_get":
            if self.active and self.active.step and self.active.step["step_id"] == params.get("step_id"):
                step = deepcopy(self.active.step)
                if step["status"] == "SUCCEEDED":
                    step["status"] = "RUNNING"
                return step
            return await self.db("get", "steps", params.get("step_id"))
        if command == "run_list":
            return dict(runs=await self.db("run_list", params.get("limit", 100)))
        if command in ("run_get", "run_export"):
            data = await self.db("run_export", params.get("run_id"))
            if command == "run_get":
                return data
            if params.get("format", "json") == "csv":
                output = io.StringIO(newline="")
                fields = [
                    "run_id",
                    "step_id",
                    "index",
                    "cycle",
                    "type",
                    "status",
                    "task_id",
                    "controller_instance_id",
                    "request_id",
                    "started_at",
                    "finished_at",
                    "elapsed_s",
                    "code",
                    "message",
                    "stop_confirmed",
                    "seconds",
                    "params",
                    "request_params",
                    "point_snapshot",
                    "sample",
                    "ab_sample",
                    "run_status",
                    "run_name",
                ]
                writer = csv.DictWriter(output, fields, extrasaction="ignore")
                writer.writeheader()
                for row in data["steps"]:
                    writer.writerow(
                        dict(
                            row,
                            run_status=data["run"]["status"],
                            run_name=data["run"]["name"],
                            **{
                                field: encode(row.get(field, {}))
                                for field in (
                                    "params",
                                    "request_params",
                                    "point_snapshot",
                                    "sample",
                                    "ab_sample",
                                )
                            },
                        )
                    )
                return dict(content=output.getvalue(), format="csv")
            return dict(content=encode(data), format="json")
        if command == "program_list":
            return dict(programs=await self.db("program_list"))
        if command == "program_get":
            return await self.db("program_get", params.get("id"))
        # 停止、续租和查询不等待这个锁；它只串行化受理及数据编辑。
        epoch = self.stop_epoch
        async with self.lock:
            if command == "program_save":
                document = program_archive(params.get("program"))
                if document.get("kind") == "python":
                    await asyncio.to_thread(Script, document)
                else:
                    validate_program(document)
                return await self.db("program_save", document, params.get("revision", 0))
            if command == "program_delete":
                await self.db("program_delete", params.get("id"), params.get("revision"))
                return {}
            if command == "program_validate":
                document = program_archive(params.get("program"))
                steps, script = await self.prepare(document)
                return dict(valid=True, step_count=len(steps), steps=steps, program=document,
                            dynamic=bool(script and script.dynamic))
            if command == "session_close":
                run = self.owned(params, connection)
                if run.step or params.get("abort"):
                    await self.stop(run, "控制会话异常退出" if params.get("abort") else "会话关闭时仍有任务")
                else:
                    try:
                        await self.finish(run, "SUCCEEDED")
                    except Exception as error:
                        await self.stop(run, f"释放控制权失败：{error}", getattr(error, "code", 3104))
                return deepcopy(run.doc)
            if command not in MOTIONS | {"wait", "program_start", "session_open"}:
                raise ValueError("不支持的执行命令")
            if epoch != self.stop_epoch:
                raise ExecutionError(3101, "请求等待受理时已收到停止")
            payload = dict(command=command, params=params)
            request_id = params.get("request_id")
            previous = await self.db("request", request_id, payload)
            if previous is not None:
                return previous
            if command == "session_open":
                run = await self.create("sdk", params.get("name", "Python 控制"), connection, epoch)
                run.doc["request_id"] = request_id
                response = deepcopy(run.doc)
            elif command == "program_start":
                document = (
                    await self.db("program_get", params["id"]) if params.get("id")
                    else program_archive(params.get("program"))
                )
                steps, script = await self.prepare(document)
                if script and not steps:
                    raise ValueError("当前条件下没有运动、等待或日志指令")
                run = await self.create("program", document["name"], "", epoch)
                run.doc["request_id"] = request_id
                run.frozen = dict(snapshot=deepcopy(document), steps=steps)
                run.doc.update(program_kind=document.get("kind", "steps"), step_count=len(steps))
                if script:
                    run.doc.update(script_log=[], line=0)
                    if script.dynamic:
                        run.doc["step_count"] = 0
                response = deepcopy(run.doc)
            else:
                if command == "wait":
                    if number(params.get("seconds"), "等待时间") < 0:
                        raise ValueError("等待时间不能为负数")
                else:
                    validate_motion(command, params)
                run = self.owned(params, connection) if params.get("session_id") else None
                if run is None:
                    if command == "wait":
                        raise ExecutionError(3101, "等待需要控制会话")
                    run = await self.create(
                        "manual", "有限步进" if command == "step_move" else "单次运动", "", epoch
                    )
                if run.abort.is_set() or not run.gate.is_set():
                    raise ExecutionError(3103, "执行已暂停或停止")
                if run.step:
                    raise ExecutionError(2003, "同一会话只能执行一个任务")
                try:
                    resolved = await self.adapter.resolve(command, params)
                except Exception as error:
                    if run.doc["mode"] == "manual" and not run.abort.is_set():
                        # 校验在派发前完成，此时只需释放这次新取得的控制权。
                        run.doc.update(message=str(error), code=getattr(error, "code", 1004))
                        try:
                            await self.finish(run, "FAILED")
                        except Exception:
                            await self.stop(run, "校验失败后无法释放控制权", 3104)
                    raise
                if run.abort.is_set():
                    raise ExecutionError(3101, "受理过程中运行已停止")
                resolved["request_params"] = {
                    key: deepcopy(value)
                    for key, value in params.items()
                    if key not in ("request_id", "session_id")
                }
                step = self.new_step(run, resolved, request_id)
                run.step = step
                response = deepcopy(step)
            try:
                if command == "program_start":
                    await self.db("snapshot", run.doc["run_id"], run.frozen)
                await self.record(run)
                if command not in ("session_open", "program_start"):
                    await self.db("put", "steps", run.step)
                await self.db("request", request_id, payload, response)
            except Exception:
                await self.stop(run, "运行记录无法写入", 3105)
                raise
            if not run.abort.is_set():
                if command == "program_start":
                    run.worker = asyncio.create_task(self.program(run, steps, script))
                elif command != "session_open":
                    run.worker = asyncio.create_task(self.single(run))
            return response

    async def create(self, mode, name, connection, epoch):
        if epoch != self.stop_epoch:
            raise ExecutionError(3101, "请求受理期间已收到停止")
        if self.stop_unconfirmed:
            raise ExecutionError(3006, "上次停止未确认，请先重试停止")
        if mode == "sdk" and connection in self.closed_connections:
            raise ExecutionError(3102, "脚本连接已关闭")
        if self.active:
            raise ExecutionError(2003, "已有程序或控制会话占用机械臂")
        if not isinstance(name, str) or not 1 <= len(name.strip()) <= 80:
            raise ValueError("运行名称应为 1–80 个字符")
        identifier = uuid.uuid4().hex
        run = SimpleNamespace(
            doc=dict(
                run_id=identifier,
                joint_angle_convention="total",
                session_id=identifier if mode == "sdk" else "",
                mode=mode,
                hardware_type=getattr(self.adapter, "hardware_type", "unknown"),
                name=name,
                status="STARTING",
                phase="idle",
                step_index=0,
                step_count=1 if mode == "manual" else 0,
                task_id=0,
                code=0,
                message="",
                started_at=utc_now(),
                controller_instance_id="",
                stop_confirmed=False,
            ),
            token="",
            connection=connection,
            heartbeat=time.monotonic(),
            started=time.monotonic(),
            gate=asyncio.Event(),
            abort=asyncio.Event(),
            step=None,
            step_started=None,
            worker=None,
            watcher=None,
            stop_task=None,
            round_started=0.0,
            arrived=0.0,
            arrived_at="",
            arrived_task=0,
            last_motion_task=0,
            previous_capture=None,
            previous_arrival=None,
            sweep_origin=None,
        )
        run.gate.set()
        self.active = run
        try:
            lease = await self.adapter.lease("acquire", "", name)
            run.token = lease["token"]
            run.doc["controller_instance_id"] = lease["controller_instance_id"]
            if run.abort.is_set() or (mode == "sdk" and connection in self.closed_connections):
                token, run.token = run.token, ""
                await self.adapter.lease("release", token)
                raise ExecutionError(3101, "运行在受理期间被停止")
            run.doc["status"] = "RUNNING"
            await self.record(run)
            if run.abort.is_set():
                raise ExecutionError(3101, "运行在受理期间被停止")
            run.watcher = asyncio.create_task(self.watch(run))
            return run
        except Exception:
            if run.token:
                await self.stop(run, "会话创建失败", 3101)
            elif self.active is run and run.stop_task is None:
                self.active = None
            raise

    async def record(self, run):
        try:
            await self.db("put", "runs", run.doc)
        except Exception as error:
            # 先禁止派发，再安排停止；不等待损坏的记录介质。
            run.abort.set()
            asyncio.create_task(self.stop(run, "运行记录无法写入", 3105))
            raise ExecutionError(3105, "运行记录无法写入") from error

    async def watch(self, run):
        try:
            while self.active is run and not run.abort.is_set():
                await asyncio.sleep(0.5)
                if run.abort.is_set() or self.active is not run:
                    break
                if run.doc["mode"] == "sdk" and time.monotonic() - run.heartbeat > self.heartbeat_timeout:
                    raise ExecutionError(3102, "脚本心跳超时")
                await self.adapter.check(run.doc["controller_instance_id"])
                await self.adapter.lease("renew", run.token)
        except Exception as error:
            await self.stop(run, str(error), getattr(error, "code", 3104))

    def new_step(self, run, row, request_id=""):
        run.doc["step_index"] += 1
        return dict(
            deepcopy(row),
            step_id=uuid.uuid4().hex,
            run_id=run.doc["run_id"],
            request_id=request_id,
            index=run.doc["step_index"],
            status="PENDING",
            task_id=0,
            code=0,
            message="",
            controller_instance_id=run.doc["controller_instance_id"],
        )

    async def checkpoint(self, run):
        while not run.gate.is_set() and not run.abort.is_set():
            if run.doc["status"] != "PAUSED":
                run.doc["status"] = "PAUSED"
                await self.record(run)
            await asyncio.sleep(0.02)
        if run.abort.is_set():
            raise ExecutionError(3101, "运行已停止")

    async def wait_stationary(self, run, step=None):
        remaining = step["seconds"] if step is not None else 0.0
        while True:
            await self.checkpoint(run)
            ready = await self.adapter.wait_ready(run.doc["controller_instance_id"], run.last_motion_task)
            # 保持异常由 manager 逐帧判定。短暂标志不修改计时，离开此步前仍须就绪。
            if ready and remaining <= 0:
                return
            tick = time.monotonic()
            await asyncio.sleep(min(0.02, remaining) if remaining > 0 else 0.02)
            if step is None or not run.gate.is_set():
                continue
            remaining = max(0.0, remaining - (time.monotonic() - tick))
            step["remaining_s"] = remaining

    async def perform(self, run):
        step = run.step
        await self.checkpoint(run)
        started = time.monotonic()
        run.step_started = started
        if step.get("ab_leg") == "start":
            run.round_started = started - run.started
        step.update(status="RUNNING", started_at=utc_now())
        run.doc.update(
            step_id=step["step_id"],
            phase=step["type"],
            task_id=0,
            source_index=step.get("source_index"),
            cycle=step.get("cycle"),
        )
        await self.db("put", "steps", step)
        await self.record(run)
        # 停止可能在落盘或目标受理期间到达，每个派发边界都再检查一次。
        await self.checkpoint(run)
        if step["type"] == "log":
            run.doc["script_log"] = (run.doc["script_log"] + [
                dict(line=step["line"], text=step["text"], index=step["index"])
            ])[-20:]
        elif step["type"] == "wait":
            await self.wait_stationary(run, step)
        else:
            if run.last_motion_task:
                await self.wait_stationary(run)
                await self.checkpoint(run)
            command = step["type"]
            if command in JOINT_STEPS:
                # 此刻上一动作已完成且未暂停。每次进入一条往返指令只取一次起点。
                origin = None
                if command == "joint_relative" or (command == "joint_sweep" and step["sweep_step"] == 1):
                    origin = self.adapter.joint_position_deg(step["params"]["joint_id"])
                if command == "joint_sweep":
                    if step["sweep_step"] == 1:
                        run.sweep_origin = origin
                    origin = run.sweep_origin
                step["request_params"] = step["params"].copy()
                if origin is not None:
                    step["origin_deg"] = step["request_params"]["origin_deg"] = origin
                step["params"] = joint_command(step, origin, self.adapter.check_joint_targets)
                command = "motor_move"
            task_id = await self.adapter.move(command, step["params"], run.token)
            step["task_id"] = run.doc["task_id"] = task_id
            if run.abort.is_set():
                await self.adapter.stop()
            await self.db("put", "steps", step)
            await self.record(run)
            result = await self.adapter.result(task_id, run.doc["controller_instance_id"])
            step["sample"] = result.get("sample", {})
            if result.get("status") != "SUCCEEDED":
                raise ExecutionError(result.get("code") or 3106, result.get("message") or "运动未成功结束")
            run.last_motion_task = task_id
            if step.get("ab_leg") == "target":
                run.arrived, run.arrived_at, run.arrived_task = (
                    time.monotonic() - run.started,
                    utc_now(),
                    task_id,
                )
        if run.abort.is_set():
            raise ExecutionError(3101, "运行已停止")
        if step.get("capture") and run.doc.get("program_kind") == "ab":
            captured = time.monotonic() - run.started
            sample = await self.adapter.sample(run.doc["controller_instance_id"], run.arrived_task)
            sample.update(
                cycle=step.get("cycle"),
                task_id=run.arrived_task,
                round_started_elapsed_s=run.round_started,
                cycle_duration_s=captured - run.round_started,
                target_arrived_at=run.arrived_at,
                target_arrived_elapsed_s=run.arrived,
                captured_elapsed_s=captured,
                captured_at=utc_now(),
                target_interval_s=None if run.previous_capture is None else captured - run.previous_capture,
                arrival_interval_s=None
                if run.previous_arrival is None
                else run.arrived - run.previous_arrival,
            )
            step["ab_sample"] = sample
            run.previous_capture, run.previous_arrival = captured, run.arrived
        step.update(status="SUCCEEDED", finished_at=utc_now(), elapsed_s=time.monotonic() - started)
        await self.db("put", "steps", step)
        run.doc.update(phase="idle", step_id="", task_id=0)
        await self.record(run)
        run.step = None
        run.step_started = None
        await self.checkpoint(run)

    async def single(self, run):
        try:
            await self.perform(run)
            if run.doc["mode"] == "manual":
                await self.finish(run, "SUCCEEDED")
        except Exception as error:
            if not run.abort.is_set():
                asyncio.create_task(self.stop(run, str(error), getattr(error, "code", 3105)))

    async def program(self, run, steps, script=None):
        try:
            if script:
                # 预览只用于预检。执行时在前一步之后恢复解释器，按当时反馈决策。
                feedback = {}
                iterator = script.rows(lambda kind, index: feedback.get((kind, index)))
            else:
                iterator = iter(steps)
            while True:
                await self.checkpoint(run)
                if script:
                    if script.dynamic:
                        feedback = self.adapter.python_feedback()
                    row = await asyncio.to_thread(next, iterator, None)
                    await self.checkpoint(run)
                else:
                    row = next(iterator, None)
                if row is None:
                    break
                if script:
                    run.doc["line"] = row["line"]
                    if row["type"] == "movej":
                        self.adapter.check_joint_targets("movej", row["params"])
                run.step = self.new_step(run, row)
                await self.perform(run)
            if script:
                run.doc["step_count"] = run.doc["step_index"]
            await self.finish(run, "SUCCEEDED")
        except Exception as error:
            if not run.abort.is_set():
                message = str(error)
                if script and run.doc.get("line") and not message.startswith("第 "):
                    message = f"第 {run.doc['line']} 行 · {message}"
                asyncio.create_task(self.stop(run, message, getattr(error, "code", 3105)))

    async def finish(self, run, status):
        if run.abort.is_set():
            return
        if run.watcher:
            run.watcher.cancel()
        await self.adapter.lease("release", run.token)
        if run.abort.is_set():
            return
        run.doc.update(
            status=status, phase="idle", finished_at=utc_now(), elapsed_s=time.monotonic() - run.started
        )
        await self.record(run)
        self.last = deepcopy(run.doc)
        run.gate.set()
        if self.active is run:
            self.active = None

    async def _stop_idle(self):
        try:
            message = await self.adapter.stop()
        except Exception as error:
            return dict(self.state(), stop_confirmed=False,
                        code=getattr(error, "code", 3006), message=str(error))
        self.stop_unconfirmed = False
        return dict(self.state(), stop_confirmed=True, code=0, message=message or "停止已确认")

    async def stop(self, run, message, code=0):
        run.abort.set()
        run.gate.set()
        if run.stop_task is None:
            self.stop_epoch += 1
            run.doc.update(status="STOPPING", message=message, code=code)
            run.stop_task = asyncio.create_task(self._stop(run, message, code))
        await asyncio.shield(run.stop_task)

    async def _stop(self, run, message, code):
        confirmed = False
        try:
            await self.adapter.stop()
            confirmed = True
        except Exception as error:
            message = f"{message}；停止未确认：{error}"
            code = 3006
        if run.worker and not run.worker.done():
            try:
                await asyncio.wait_for(asyncio.shield(run.worker), 12.0)
            except asyncio.TimeoutError:
                run.worker.cancel()
                confirmed = False
                code, message = 3006, message + "；任务退出未确认"
        # 令牌已撤销，即使 action 的接受响应迟到也不能再触发有效派发。
        run.doc.update(
            status="CANCELED" if confirmed and not code else "FAILED",
            phase="idle",
            message=message,
            code=code,
            stop_confirmed=confirmed,
            finished_at=utc_now(),
            elapsed_s=time.monotonic() - run.started,
        )
        self.stop_unconfirmed = not confirmed
        if run.step:
            run.step.update(
                status=run.doc["status"],
                code=code,
                message=message,
                stop_confirmed=confirmed,
                finished_at=utc_now(),
                elapsed_s=0.0 if run.step_started is None else time.monotonic() - run.step_started,
            )
        try:
            if run.step:
                await self.db("put", "steps", run.step)
            await self.db("put", "runs", run.doc)
            await self.db(
                "event", run.doc["run_id"], "stop", dict(confirmed=confirmed, code=code, message=message)
            )
        except Exception:
            run.doc.update(code=3105, message=message + "；运行记录无法写入")
        self.last = deepcopy(run.doc)
        if self.active is run:
            self.active = None

    async def close(self):
        if self.active:
            await self.stop(self.active, "执行服务关闭", 3104)
