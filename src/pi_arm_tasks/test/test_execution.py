import asyncio
from copy import deepcopy
import tempfile
import unittest
import uuid
from pathlib import Path

from pi_arm_tasks.execution.engine import Engine, ExecutionError
from pi_arm_tasks.execution.plan import validate_program
from pi_arm_tasks.execution.store import Store


class Adapter:
    def __init__(self):
        self.token = ""
        self.instance = "controller-one"
        self.moves = []
        self.release = asyncio.Event()
        self.release.set()
        self.arrive = asyncio.Event()
        self.arrive.set()
        self.stop_count = 0
        self.stop_failed = False
        self.moving = False
        self.flag_pulse = False

    async def lease(self, operation, token, name=""):
        if operation == "acquire":
            if self.token:
                raise ExecutionError(2003, "busy")
            self.token = uuid.uuid4().hex
        elif not token or token != self.token:
            raise ExecutionError(3101, "invalid lease")
        elif operation == "release":
            self.token = ""
        return dict(token=self.token, controller_instance_id=self.instance)

    async def check(self, instance, *, stationary=False):
        if instance != self.instance:
            raise ExecutionError(3104, "controller restarted")
        if stationary and self.moving:
            raise ExecutionError(2001, "motion during wait")

    async def wait_ready(self, instance, task_id):
        await self.check(instance, stationary=True)
        return not self.flag_pulse

    async def stop(self):
        self.stop_count += 1
        self.token = ""
        self.arrive.set()
        if self.stop_failed:
            raise ExecutionError(3006, "hold failed")

    async def resolve(self, command, params):
        return (
            dict(type="wait", seconds=params["seconds"])
            if command == "wait"
            else dict(type=command, params=deepcopy(params))
        )

    async def freeze(self, steps):
        return deepcopy(steps)

    async def move(self, command, params, token):
        await self.release.wait()
        if not token or token != self.token:
            raise ExecutionError(3101, "revoked lease")
        self.moves.append(deepcopy(params))
        return len(self.moves)

    async def result(self, task_id, instance):
        await self.arrive.wait()
        return dict(status="SUCCEEDED", code=0)


async def until(condition, timeout_s=4.0):
    deadline = asyncio.get_running_loop().time() + timeout_s
    while not condition():
        if asyncio.get_running_loop().time() >= deadline:
            raise AssertionError("condition timed out")
        await asyncio.sleep(0.01)


class ExecutionTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.store = Store(Path(self.directory.name) / "test.db")
        self.adapter = Adapter()
        self.engine = Engine(self.adapter, self.store)

    async def asyncTearDown(self):
        self.adapter.release.set()
        await self.engine.close()
        await asyncio.sleep(0.05)
        self.store.close()
        self.directory.cleanup()

    async def open(self):
        result = await self.engine.command(
            "session_open", dict(name="test", request_id=uuid.uuid4().hex), "client"
        )
        return result["session_id"]

    async def submit(self, session, request=None, command="move", **params):
        data = dict(session_id=session, request_id=request or uuid.uuid4().hex)
        if command == "move":
            data.update(targets=[1.0] * 6, max_speed=2.0)
        data.update(params)
        return await self.engine.command(command, data, "client")

    async def test_duplicate_requests_and_frozen_parameters(self):
        session = await self.open()
        self.adapter.arrive.clear()
        request = uuid.uuid4().hex
        first, second = await asyncio.gather(self.submit(session, request), self.submit(session, request))
        self.assertEqual(first["step_id"], second["step_id"])
        await until(lambda: len(self.adapter.moves) == 1)
        with self.assertRaises(ExecutionError):
            await self.submit(session)
        self.adapter.arrive.set()
        await until(lambda: self.engine.active.step is None)
        self.assertEqual(self.store.get("steps", first["step_id"])["status"], "SUCCEEDED")
        self.assertEqual(len(self.adapter.moves), 1)
        with self.assertRaises(ValueError):
            await self.submit(session, request, max_speed=3.0)

    async def test_rejected_manual_target_releases_without_stopping_hardware(self):
        async def reject(command, params):
            raise ValueError("点位不存在")

        self.adapter.resolve = reject
        with self.assertRaisesRegex(ValueError, "点位不存在"):
            await self.engine.command("move_to_point", dict(
                point="missing", motion="movej", request_id=uuid.uuid4().hex))
        state = self.engine.state()
        self.assertEqual((state["status"], state["message"]), ("FAILED", "点位不存在"))
        self.assertFalse(state["stop_unconfirmed"])
        self.assertEqual((self.adapter.token, self.adapter.moves, self.adapter.stop_count), ("", [], 0))
        await self.open()

    async def test_pause_wait_preserves_time_and_ownership(self):
        session = await self.open()
        step = await self.submit(session, command="wait", seconds=0.3)
        await asyncio.sleep(0.08)
        await self.engine.command("execution_pause", {})
        remaining = self.engine.active.step["remaining_s"]
        await asyncio.sleep(0.2)
        self.assertAlmostEqual(self.engine.active.step["remaining_s"], remaining, delta=0.03)
        self.assertTrue(self.adapter.token)
        with self.assertRaises(ExecutionError):
            await self.open()
        await self.engine.command("execution_resume", {})
        await until(lambda: self.engine.active.step is None)
        self.assertGreater(self.store.get("steps", step["step_id"])["elapsed_s"], 0.45)

    async def test_transient_flag_does_not_restart_wait_or_allow_dispatch(self):
        session = await self.open()
        self.adapter.flag_pulse = True
        await self.submit(session, command="wait", seconds=0.06)
        await until(lambda: self.engine.active.step.get("remaining_s") == 0)
        self.assertEqual(self.adapter.stop_count, 0)
        self.adapter.flag_pulse = False
        await until(lambda: self.engine.active.step is None)
        await self.submit(session)
        await until(lambda: self.engine.active.step is None)
        self.adapter.flag_pulse = True
        await self.submit(session)
        await asyncio.sleep(0.07)
        self.assertEqual(len(self.adapter.moves), 1)
        self.adapter.flag_pulse = False
        await until(lambda: self.engine.active.step is None)
        self.assertEqual(len(self.adapter.moves), 2)

    async def test_release_error_ends_session_with_confirmed_stop(self):
        session = await self.open()
        self.adapter.token = "revoked"
        result = await self.engine.command("session_close", dict(session_id=session), "client")
        self.assertEqual(result["status"], "FAILED")
        self.assertTrue(result["stop_confirmed"])
        self.assertIsNone(self.engine.active)

    async def test_pause_motion_is_a_step_boundary(self):
        session = await self.open()
        self.adapter.arrive.clear()
        await self.submit(session)
        await until(lambda: bool(self.adapter.moves))
        await self.engine.command("execution_pause", {})
        self.assertEqual(self.engine.state()["status"], "PAUSING")
        self.assertEqual(self.adapter.stop_count, 0)
        self.adapter.arrive.set()
        await until(lambda: self.engine.state()["status"] == "PAUSED")
        with self.assertRaises(ExecutionError):
            await self.submit(session)
        await self.engine.command("execution_stop", {})
        with self.assertRaises(ExecutionError):
            await self.engine.command("execution_resume", {})

    async def test_late_acceptance_after_stop_cannot_dispatch(self):
        session = await self.open()
        self.adapter.release.clear()
        step = await self.submit(session)
        await until(lambda: self.engine.active.step["status"] == "RUNNING")
        stop = asyncio.create_task(self.engine.command("execution_stop", {}))
        await until(lambda: self.adapter.stop_count > 0)
        self.adapter.release.set()
        await stop
        self.assertEqual(self.adapter.moves, [])
        self.assertEqual(self.store.get("steps", step["step_id"])["status"], "CANCELED")

    async def test_stop_fences_requests_waiting_for_admission(self):
        await self.engine.lock.acquire()
        request = asyncio.create_task(
            self.engine.command("move", dict(targets=[0.0] * 6, max_speed=2.0, request_id="late-manual"))
        )
        await asyncio.sleep(0.02)
        await self.engine.command("execution_stop", {})
        self.engine.lock.release()
        with self.assertRaises(ExecutionError):
            await request
        self.assertEqual(self.adapter.moves, [])
        self.assertIsNone(self.engine.active)

    async def test_cancel_old_run_does_not_stop_next_owner(self):
        first = await self.open()
        await self.engine.command("session_close", dict(session_id=first), "client")
        second = await self.open()
        with self.assertRaises(ExecutionError):
            await self.engine.command("execution_stop", dict(run_id=first))
        self.assertEqual(self.engine.state()["session_id"], second)
        self.assertEqual(self.adapter.stop_count, 0)

    async def test_handle_cancel_only_stops_its_active_step(self):
        session = await self.open()
        first = await self.submit(session, command="wait", seconds=0)
        await self.engine.active.worker
        second = await self.submit(session, command="wait", seconds=30)

        async def cancel(step, connection="client"):
            return await self.engine.command(
                "task_cancel", dict(run_id=session, step_id=step["step_id"]), connection
            )

        self.assertEqual((await cancel(first))["status"], "SUCCEEDED")
        with self.assertRaises(ExecutionError):
            await cancel(second, "another connection")
        self.assertEqual(self.engine.active.step["step_id"], second["step_id"])
        self.assertEqual(self.adapter.stop_count, 0)
        self.assertTrue((await cancel(second))["stop_confirmed"])
        self.assertEqual((await cancel(second))["status"], "CANCELED")
        self.assertEqual(self.adapter.stop_count, 1)

    async def test_disconnect_during_acquire_only_releases_its_lease(self):
        entered, release = asyncio.Event(), asyncio.Event()
        lease = self.adapter.lease

        async def delayed_lease(operation, token, name=""):
            if operation == "acquire":
                entered.set()
                await release.wait()
            return await lease(operation, token, name)

        self.adapter.lease = delayed_lease
        for connection, owner in (("first", "another-owner"), ("second", "")):
            entered.clear()
            release.clear()
            self.adapter.token = owner
            opening = asyncio.create_task(self.engine.command(
                "session_open", dict(request_id=connection), connection
            ))
            await entered.wait()
            await self.engine.command("connection_lost", {}, connection)
            release.set()
            with self.assertRaises(ExecutionError):
                await opening
            self.assertEqual(self.adapter.token, owner)
            self.assertEqual(self.adapter.stop_count, 0)
            self.assertIsNone(self.engine.active)

    async def test_stop_during_program_freeze_prevents_start(self):
        entered, release = asyncio.Event(), asyncio.Event()

        async def freeze(steps):
            entered.set()
            await release.wait()
            return deepcopy(steps)

        self.adapter.freeze = freeze
        request = asyncio.create_task(
            self.engine.command(
                "program_start",
                dict(
                    program=dict(name="late", steps=[dict(type="wait", seconds=1)]), request_id="late-program"
                ),
            )
        )
        await entered.wait()
        await self.engine.command("execution_stop", {})
        release.set()
        with self.assertRaises(ExecutionError):
            await request
        self.assertIsNone(self.engine.active)
        self.assertEqual(self.adapter.token, "")

    async def test_disconnect_stops_sdk_but_not_program(self):
        session = await self.open()
        await self.submit(session, command="wait", seconds=10.0)
        await self.engine.command("connection_lost", {}, "client")
        self.assertEqual(self.engine.state()["code"], 3102)
        with self.assertRaises(ExecutionError):
            await self.open()
        document = dict(name="autonomous", steps=[dict(type="wait", seconds=0.15)])
        result = await self.engine.command(
            "program_start", dict(program=document, request_id="program-1"), "browser"
        )
        await self.engine.command("connection_lost", {}, "browser")
        await until(lambda: self.engine.active is None)
        self.assertEqual(self.store.get("runs", result["run_id"])["status"], "SUCCEEDED")

    async def test_stop_failure_never_advances_program(self):
        self.adapter.arrive.clear()
        move = dict(type="move", params=dict(targets=[1.0] * 6, max_speed=2.0))
        await self.engine.command(
            "program_start", dict(program=dict(name="test", steps=[move, move]), request_id="program")
        )
        await until(lambda: len(self.adapter.moves) == 1)
        self.adapter.stop_failed = True
        await self.engine.command("execution_stop", {})
        self.assertFalse(self.engine.state()["stop_confirmed"])
        self.assertTrue(self.engine.state()["stop_unconfirmed"])
        self.assertEqual(self.engine.state()["status"], "FAILED")
        self.assertEqual(len(self.adapter.moves), 1)
        with self.assertRaises(ExecutionError):
            await self.open()
        retry = await self.engine.command("execution_stop", {})
        self.assertFalse(retry["stop_confirmed"])
        self.assertEqual(retry["message"], "hold failed")
        self.adapter.stop_failed = False
        count = self.adapter.stop_count
        retry, duplicate = await asyncio.gather(
            self.engine.command("execution_stop", {}), self.engine.command("execution_stop", {}))
        self.assertEqual(retry, duplicate)
        self.assertEqual(self.adapter.stop_count, count + 1)
        self.assertTrue(retry["stop_confirmed"])
        self.assertFalse(self.engine.state()["stop_unconfirmed"])
        self.assertEqual((retry["code"], retry["message"]), (0, "停止已确认"))
        self.assertFalse(self.store.get("runs", retry["run_id"])["stop_confirmed"])
        await self.open()

    async def test_heartbeat_and_controller_restart(self):
        session = await self.open()
        self.engine.heartbeat_timeout = 0.1
        await self.submit(session, command="wait", seconds=10.0)
        await until(lambda: self.engine.active is None)
        self.assertEqual(self.engine.state()["code"], 3102)
        self.engine.heartbeat_timeout = 3.0
        await self.open()
        self.adapter.instance = "controller-two"
        await until(lambda: self.engine.active is None)
        self.assertEqual(self.engine.state()["code"], 3104)

    async def test_disk_failure_prevents_motion(self):
        session = await self.open()
        original = self.store.put

        def fail(*_):
            raise OSError("disk full")

        self.store.put = fail
        with self.assertRaises(Exception):
            await self.submit(session)
        await until(lambda: self.engine.active is None)
        self.assertGreater(self.adapter.stop_count, 0)
        self.assertEqual(self.adapter.moves, [])
        self.store.put = original

    async def test_unexpected_motion_during_wait_prevents_next_step(self):
        await self.engine.command(
            "program_start",
            dict(
                program=dict(
                    name="wait guard",
                    steps=[
                        dict(type="wait", seconds=2.0),
                        dict(type="move", params=dict(targets=[0.0] * 6, max_speed=2.0)),
                    ],
                ),
                request_id="wait-guard",
            ),
        )
        await until(lambda: self.engine.state()["phase"] == "wait")
        self.adapter.moving = True
        await until(lambda: self.engine.active is None)
        self.assertEqual(self.engine.state()["status"], "FAILED")
        self.assertTrue(self.engine.state()["stop_confirmed"])
        self.assertEqual(self.adapter.moves, [])

    async def test_program_name_conflict_does_not_delete_another_program(self):
        first = self.store.program_save(dict(name="one", steps=[dict(type="wait", seconds=1)]), 0)
        with self.assertRaises(ValueError):
            self.store.program_save(dict(name="one", steps=[dict(type="wait", seconds=2)]), 0)
        self.assertEqual(self.store.program_get(first["id"]), first)

    async def test_python_is_data_only_until_start_and_rechecks_feedback(self):
        feedback = {("angle", 1): 7, ("current", 5): -0.5, ("torque", 5): -0.48}
        self.adapter.python_feedback = feedback.copy
        self.adapter.joint_position_deg = lambda axis: feedback["angle", axis]
        self.adapter.check_joint_targets = lambda cmd, p: None
        doc = dict(name="反馈", kind="python", source=(
            'arm.move_absolute(1, 9)\n'
            'print("反馈", arm.angle(1), arm.current(5), arm.torque(5))\n'
            'if arm.angle(1) < 8:\n    arm.move_relative(1, 2)'))
        saved = await self.engine.command("program_save", dict(program=doc))
        self.assertEqual(saved["source"], doc["source"])
        preview = await self.engine.command("program_validate", dict(program=doc))
        self.assertTrue(preview["dynamic"])
        self.assertEqual(preview["steps"][1]["text"], "反馈 9 -0.5 -0.48")
        self.assertEqual(preview["step_count"], 2)
        self.assertFalse(self.adapter.token or self.adapter.moves or self.adapter.stop_count)
        self.adapter.arrive.clear()
        run = await self.engine.command("program_start", dict(id=saved["id"], request_id="py-live"))
        self.assertEqual(run["step_count"], 0)
        await until(lambda: self.adapter.moves)
        await self.engine.command("execution_pause", {})
        self.adapter.arrive.set()
        await until(lambda: self.engine.state()["status"] == "PAUSED")
        self.assertFalse(self.engine.state()["script_log"])
        feedback["angle", 1] = 7.5
        await self.engine.command("execution_resume", {})
        await until(lambda: not self.engine.active)
        record = self.store.run_export(run["run_id"])
        self.assertEqual(record["run"]["status"], "SUCCEEDED")
        self.assertEqual([r["line"] for r in record["steps"]], [1, 2, 4])
        self.assertEqual(record["steps"][1]["text"], "反馈 7.5 -0.5 -0.48")
        self.assertEqual(self.adapter.moves[-1]["target_angle"], 9.5)
        self.assertEqual(record["run"]["snapshot"]["source"], doc["source"])

    async def test_python_stop_interrupts_script_before_motion(self):
        self.adapter.python_feedback = lambda: {}
        self.adapter.check_joint_targets = lambda cmd, p: None
        doc = dict(name="停止", kind="python", source="arm.wait(10)\narm.move_absolute(1, 5)")
        await self.engine.command("program_start", dict(program=doc, request_id="py-stop"))
        await until(lambda: self.engine.state()["phase"] == "wait")
        await self.engine.command("execution_stop", {})
        self.assertEqual(self.engine.state()["status"], "CANCELED")
        self.assertFalse(self.adapter.moves)

    async def test_joint_program_reanchors_relative_but_not_sweep(self):
        readings = iter([10.0, 12.03, 14.06, 14.09])
        selected = []

        def measure(axis):
            selected.append(axis)
            return next(readings)

        self.adapter.joint_position_deg = measure
        self.adapter.check_joint_targets = lambda cmd, p: self.assertEqual(cmd, "motor_move")
        absolute = dict(type="joint_absolute", params=dict(joint_id=2, target_angle=10))
        relative = dict(type="joint_relative", params=dict(joint_id=2, delta=2))
        sweep = dict(type="joint_sweep", params=dict(
            joint_id=2, delta=-2, count=2, cycles=2, dwell_s=0.001, max_speed=3, output_speed_limit=4))
        doc = dict(name="往返", steps=[absolute, relative, relative, dict(type="repeat", count=2, steps=[sweep])])
        saved = await self.engine.command("program_save", dict(program=doc))
        run = await self.engine.command("program_start", dict(id=saved["id"], request_id="sweep"))
        await until(lambda: not self.engine.active)
        record = self.store.run_export(run["run_id"])
        self.assertEqual(record["run"]["status"], "SUCCEEDED")
        self.assertEqual(selected, [2] * 4)
        self.assertEqual(run["step_count"], 35)
        self.assertEqual([m["target_angle"] for m in self.adapter.moves[:3]], [10, 12, 14.03])
        for iteration, origin in enumerate([14.06, 14.09]):
            rows = record["steps"][3+iteration*16:19+iteration*16]
            self.assertEqual([r["type"] for r in rows], ["joint_sweep", "wait"] * 8)
            for row, k in zip(rows[::2], [1, 2, 1, 0] * 2):
                self.assertEqual(row["cycle"], iteration + 1)
                self.assertEqual(row["origin_deg"], origin)
                self.assertEqual(row["request_params"]["delta"], -2)
                self.assertEqual(row["params"], dict(joint_id=2, target_angle=origin - 2*k,
                                                     max_speed=3, output_speed_limit=4))
        self.assertEqual(record["run"]["snapshot"]["steps"], doc["steps"])
        self.assertNotIn("origin_deg", self.store.program_get(saved["id"])["steps"][-1]["steps"][0]["params"])

    async def test_sweep_checks_turnaround_before_first_dispatch(self):
        def check(command, params):
            if abs(params["target_angle"]) > 60:
                raise ValueError("J4 目标超限")

        self.adapter.check_joint_targets = check
        self.adapter.joint_position_deg = lambda joint_id: 57.0
        step = dict(type="joint_sweep", params=dict(joint_id=4, count=2, delta=2))
        await self.engine.command("program_start", dict(program=dict(name="limit", steps=[step]),
                                                        request_id="outside"))
        await until(lambda: not self.engine.active)
        self.assertEqual(self.adapter.moves, [])
        self.assertEqual(self.engine.state()["status"], "FAILED")
        self.assertIn("J4", self.engine.state()["message"])

    async def test_sweep_stop_prevents_following_moves(self):
        self.adapter.check_joint_targets = lambda cmd, p: None
        self.adapter.joint_position_deg = lambda axis: 9.0
        self.adapter.arrive.clear()
        step = dict(type="joint_sweep", params=dict(joint_id=3, count=3, delta=2))
        run = await self.engine.command("program_start", dict(program=dict(name="stop", steps=[step]),
                                                              request_id="stop-test"))
        await until(lambda: len(self.adapter.moves) == 1)
        await self.engine.command("execution_stop", dict(run_id=run["run_id"]))
        await until(lambda: not self.engine.active)
        self.assertEqual(len(self.adapter.moves), 1)
        self.assertEqual(self.engine.state()["status"], "CANCELED")

    def test_sweep_validates_parameters_and_total_cost(self):
        def expand(**changes):
            p = dict(joint_id=6, count=1, delta=-2)
            p.update(changes)
            return validate_program(dict(name="p", steps=[dict(type="joint_sweep", params=p)]))

        for changes in (dict(joint_id=True), dict(joint_id=7), dict(joint_id=0), dict(count=1.5),
                        dict(cycles=0), dict(count=True), dict(dwell_s=-1), dict(delta=float("nan")),
                        dict(delta=0), dict(delta=True), dict(max_speed=21), dict(output_speed_limit=0.15),
                        dict(count=2501, dwell_s=1), dict(count=10000, cycles=10000), dict(target_angle=0)):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                expand(**changes)
        self.assertEqual(len(expand(count=2500, dwell_s=1)), 10000)
        self.assertEqual(len(expand(count=1, cycles=2)), 4)
        with self.assertRaises(ValueError):
            validate_program(dict(name="x", steps=[dict(type="joint_relative", point_id="A",
                                                        params=dict(joint_id=1, delta=1))]))

    async def test_restart_interrupts_records_and_never_replays(self):
        session = await self.open()
        step = await self.submit(session, command="wait", seconds=5.0)
        self.store.interrupt_unfinished()
        self.assertEqual(self.store.get("runs", session)["status"], "INTERRUPTED")
        self.assertEqual(self.store.get("steps", step["step_id"])["status"], "INTERRUPTED")


class PlanTests(unittest.TestCase):
    def test_speed_ceilings_and_saved_values(self):
        for kind, params, fields in [
            ("move", dict(targets=[0]*6, max_speed=20), ["max_speed"]),
            ("movej", dict(target=[0]*6, vel=20, acc=5), ["vel"]),
            ("movel", dict(target=[0]*6, linear_vel=200, linear_acc=200, angular_vel=20, angular_acc=20),
             ["linear_vel", "angular_vel"]),
        ]:
            params["output_speed_limit"] = 20
            for field in fields + ["output_speed_limit"]:
                with self.subTest(kind=kind, field=field):
                    def plan(value):
                        row = dict(type=kind, params={**params, field: value})
                        return validate_program(dict(schema_version=2, name="test", steps=[row]))[0]["params"]

                    self.assertEqual(plan(params[field]), params)
                    self.assertEqual(plan(10)[field], 10)
                    with self.assertRaises(ValueError):
                        plan(params[field] + 0.001)

    def test_single_level_bounded_repeat(self):
        result = validate_program(
            dict(name="test", steps=[dict(type="repeat", count=3, steps=[dict(type="wait", seconds=0)])])
        )
        self.assertEqual([r["cycle"] for r in result], [1, 2, 3])
        for count in (True, -1, 10001):
            with self.assertRaises(ValueError):
                validate_program(
                    dict(
                        name="bad",
                        steps=[dict(type="repeat", count=count, steps=[dict(type="wait", seconds=0)])],
                    )
                )
