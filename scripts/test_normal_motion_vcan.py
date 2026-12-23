#!/usr/bin/env python3
"""Normal manager/JTC/RealBackend integration; refuses any interface except vcan0."""
import argparse
import asyncio
import json
import socket
import struct

import websockets


async def main(url):
    async with websockets.connect(url) as ws:
        async def until(predicate):
            async def receive():
                while True:
                    value = json.loads(await ws.recv())
                    if predicate(value):
                        return value
            return await asyncio.wait_for(receive(), 30)

        state = await until(lambda m: m.get('type') == 'state' and m.get('state_available') and m.get('can_interface') and all(m.get('motor_fresh', [False])))
        assert state['can_interface'] == 'vcan0' and state['hardware_type'] == 'real', state
        assert not state['commissioning'], state
        seq = 0

        async def command(name, params=None):
            nonlocal seq
            seq += 1
            await ws.send(json.dumps({'cmd': name, 'msg_id': seq, 'params': params or {}}))
            reply = await until(lambda m: m.get('type') == 'rsp' and m['msg_id'] == seq)
            assert reply['code'] == 0, reply
            return reply

        await asyncio.sleep(.5)  # manager requires three stationary feedback publications
        await command('enable_motor', {'motor_id': 0})
        await until(lambda m: m.get('robot_state') == 'READY')
        bus = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        bus.bind(('vcan0',))
        bus.setblocking(False)
        frames = []

        async def capture():
            while True:
                raw = await asyncio.get_running_loop().sock_recv(bus, 16)
                can_id, length, data = struct.unpack('=IB3x8s', raw)
                frames.append((can_id-0x140, data))

        async def check_hold(start):
            # The emulator replies with temperature 25 in byte 1. Only requests have zero.
            ready = await until(lambda m: m.get('robot_state') == 'READY')
            assert not ready['motion_stop_pending'] and not ready['motion_stop_failed']
            assert all(ready['motor_enabled']) and all(ready['motor_fresh'])
            targets = {i: struct.unpack_from('<i', data, 4)[0] for i, data in frames[start:]
                       if data[:2] == b'\xa4\x00'}
            assert set(targets) == set(range(1, 7)), targets
            at_rest = len(frames)
            await asyncio.sleep(.2)
            assert not any(data[0] == 0x81 for _, data in frames), 'position hold was released'
            assert not any(data[:2] == b'\xa4\x00' for _, data in frames[at_rest:]), 'stale position write'
            state = await until(lambda m: m.get('type') == 'state' and m.get('robot_state') == 'READY')
            assert set(state['motor_ids']) == set(targets)
            for motor, angle in zip(state['motor_ids'], state['raw_protocol_positions_deg'], strict=True):
                assert abs(targets[motor] - angle * 100) < .51, (motor, angle, targets[motor])

        task = asyncio.create_task(capture())
        try:
            accepted = await command('motor_move', {'joint_id': 1, 'target_angle': .2, 'max_speed': .2})
            task_id = accepted['data']['task_id']
            result = await until(lambda m: m.get('task', {}).get('task_id') == task_id and m['task']['status'] in (2, 3, 4))
            assert result['task']['status'] == 2, result['task']
            await check_hold(0)
            print('PASS DirectMove retains the final six-motor position target', flush=True)
            frames.clear()
            accepted = await command('motor_move', {'joint_id': 1, 'target_angle': 2.0, 'max_speed': .2})
            task_id = accepted['data']['task_id']
            await until(lambda m: m.get('task', {}).get('task_id') == task_id and m['task']['status'] == 1)
            await asyncio.sleep(.3)
            assert any(data[:2] == b'\xa4\x00' for _, data in frames), 'motion must already be on the bus'
            start = len(frames)
            stopped = await command('stop_motion')
            assert stopped['data']['stop_confirmed'] and not stopped['data']['stop_unconfirmed'], stopped
            result = await until(lambda m: m.get('task', {}).get('task_id') == task_id and m['task']['status'] in (3, 4))
            assert result['task']['status'] == 3, result['task']
            await check_hold(start)
            print('PASS stop_motion holds all six positions without stale writes', flush=True)
        finally:
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass
            bus.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='ws://127.0.0.1:8766')
    asyncio.run(main(parser.parse_args().url))
