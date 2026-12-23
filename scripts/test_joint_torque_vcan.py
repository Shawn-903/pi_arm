"""Normal ROS backend with the zero-pose fixed-load vcan0 emulator only."""
import argparse
import asyncio
import json
import socket
import struct
import subprocess

import websockets


async def until(ws, predicate):
    async with asyncio.timeout(6):
        while True:
            message = json.loads(await ws.recv())
            if predicate(message):
                return message


async def capture(bus, frames):
    while True:
        raw = await asyncio.get_running_loop().sock_recv(bus, 16)
        cid, size, data = struct.unpack("=IB3x8s", raw)
        if size == 8 and data[0] in (0xA1, 0x81, 0xA4) and data[1] == 0:
            frames.append((cid - 0x140, data[0], struct.unpack_from("<h", data, 4)[0]))


async def check(case):
    url = "ws://127.0.0.1:8766"
    async with websockets.connect(url) as ws, websockets.connect(url) as observer:
        for client in (ws, observer):
            state = await until(client, lambda m: m.get("type") == "state")
            if state.get("can_interface") != "vcan0" or state.get("commissioning") is not False:
                raise RuntimeError("requires normal vcan0")

        async def command(seq, cmd, reject=False, **params):
            await ws.send(json.dumps(dict(type="req", msg_id=seq, cmd=cmd, params=params)))
            reply = await until(ws, lambda m: m.get("type") == "rsp" and m["msg_id"] == seq)
            assert (reply["code"] != 0) == reject, reply
            return reply.get("data")

        await command(1, "enable_motor", motor_id=0)
        await until(ws, lambda m: m.get("control_permitted") and m.get("motor_test_permitted"))
        await asyncio.sleep(0.3)
        with socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
            bus.bind(("vcan0",))
            bus.setblocking(False)
            frames = []
            reader = asyncio.create_task(capture(bus, frames))
            try:
                for seq, bad in enumerate(([1], [0]*6, [True]*6), 2):
                    await command(seq, "torque_start", reject=True, joint_torques_nm=bad)
                result = await command(5, "torque_start", joint_torques_nm=[1,2,3,1,1,1])
                token = result["session_id"]
                assert not frames
                await command(6, "torque_heartbeat", session_id=token)
                await until(ws, lambda m: m.get("torque", {}).get("streaming"))
                if case == "stop":
                    await command(7, "torque_start", reject=True, motor_id=3, torque_nm=1)
                    await command(8, "stop_motion")
                elif case == "disconnect":
                    await ws.close()
                final = await until(observer, lambda m: m.get("torque", {}).get("session_id") == token
                                    and not m["torque"]["active"] and not any(m["torque"]["iq_raw"]))
                status = final["torque"]["status"]
                assert not final["motion_stop_failed"], status
                if case == "missing":
                    assert "missing A1" in status, status
                await asyncio.sleep(0.12)
            finally:
                reader.cancel()
                await asyncio.gather(reader, return_exceptions=True)
            assert not any(op == 0xA4 for _, op, _ in frames)
            targets = [(i, raw) for i, op, raw in frames if op == 0xA1]
            expected = list(enumerate([-8,-20,18,61,-61,-64], 1))
            assert targets and targets == expected * (len(targets) // 6), targets[:12]
            for motor in range(1, 7):
                ops = [op for i, op, _ in frames if i == motor]
                assert ops[-1] == 0x81 and 0xA1 not in ops[ops.index(0x81):], ops
            print("PASS", case, len(targets) // 6, "batches", status)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--missing", action="store_true", help="emulator --drop-torque-ack 4")
    args = parser.parse_args()
    link = json.loads(subprocess.check_output(["ip", "-j", "-d", "link", "show", "vcan0"]))[0]
    if link["linkinfo"]["info_kind"] != "vcan" or not __debug__:
        raise RuntimeError("requires virtual CAN and assertions")
    for scenario in (["missing"] if args.missing else ["timeout", "disconnect", "stop"]):
        asyncio.run(check(scenario))
