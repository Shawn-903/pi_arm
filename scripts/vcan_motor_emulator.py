#!/usr/bin/env python3
"""Minimal six-motor SocketCAN responder for Pi Arm integration tests."""

from __future__ import annotations

import argparse
import signal
import socket
import struct
from dataclasses import dataclass

CAN_FRAME = struct.Struct("=IB3x8s")
CAN_BASE = 0x140


@dataclass
class Motor:
    angle_raw: int = 0
    speed_dps: int = 0
    enabled: bool = False
    error: int = 0
    iq_raw: int = 0


def signed_56_le(value: int) -> bytes:
    return int(value).to_bytes(7, byteorder="little", signed=True)


def response(motor: Motor, request: bytes) -> bytes | None:
    command = request[0]
    if command == 0x92:
        return bytes([command]) + signed_56_le(motor.angle_raw)
    if command in (0x07, 0x80, 0x81, 0xA4):
        motor.iq_raw = 0
    if command in (0x9C, 0xA1, 0xA4):
        if command == 0xA1:
            # 固定负载模型。转矩环跟随给定值，输出轴角度保持原值。
            if not motor.enabled or motor.error:
                return None
            motor.iq_raw = int.from_bytes(request[4:6], "little", signed=True)
        if command == 0xA4:
            motor.angle_raw = int.from_bytes(request[4:8], "little", signed=True)
        return struct.pack("<Bb h h H", command, 25, motor.iq_raw, motor.speed_dps, 0)
    if command == 0x9A:
        motor_state = 0x30 if motor.enabled else 0x01
        return struct.pack("<Bb h h BB", command, 25, 2400, 0, motor_state, motor.error)
    if command == 0x07:
        motor.enabled = False
        motor.speed_dps = 0
        motor.error = 0
        return None  # Section 29: reboot has no ACK.
    if command == 0x88:
        motor.enabled = True
    elif command == 0x80:
        motor.enabled = False
    elif command == 0x81:
        motor.speed_dps = 0
    elif command == 0x9B:
        motor.error = 0
    elif command == 0x19:
        # Real hardware acknowledges the ROM write, but the new zero takes
        # effect only after a power cycle. Keep the current live angle.
        pass
    else:
        return None
    return bytes([command]) + bytes(7)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("interface", nargs="?", default="vcan0")
    parser.add_argument("--trace", action="store_true", help="print each received request")
    parser.add_argument("--freeze-motion", action="store_true", help="ACK positions without moving (watchdog tests)")
    parser.add_argument("--drop-torque-ack", type=int, choices=range(1, 7))
    parser.add_argument("--effort-deflection", action="store_true",
                        help="virtual test fixture: deflect CAN 5 by four output degrees once")
    args = parser.parse_args()
    deflections = 0
    if args.effort_deflection:
        import json
        import subprocess
        if args.interface != "vcan0" or json.loads(subprocess.check_output(
                ["ip", "-j", "-d", "link", "show", "vcan0"]))[0]["linkinfo"]["info_kind"] != "vcan":
            raise RuntimeError("virtual CAN fixture only")

    bus = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    bus.bind((args.interface,))
    motors = {motor_id: Motor() for motor_id in range(1, 7)}
    running = True

    def stop(_signum: int, _frame: object) -> None:
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    bus.settimeout(0.2)
    print(f"Pi Arm vcan emulator listening on {args.interface}")

    while running:
        try:
            raw = bus.recv(CAN_FRAME.size)
        except TimeoutError:
            continue
        can_id, length, payload = CAN_FRAME.unpack(raw)
        motor_id = (can_id & 0x7FF) - CAN_BASE
        if length != 8 or motor_id not in motors:
            continue
        if args.trace:
            print(
                f"RX motor_id={motor_id} opcode=0x{payload[0]:02X}",
                flush=True,
            )
        if args.effort_deflection and motor_id == 5 and payload[0] == 0xA1:
            deflections += 1
            if deflections == 6:
                motors[5].angle_raw = 4 * 6 * 100
        if args.freeze_motion and payload[0] == 0xA4:
            # Freeze the encoder position, but still acknowledge the A4 command.
            reply = bytes([0xA4]) + response(motors[motor_id], bytes([0x9C]) + bytes(7))[1:]
        else:
            reply = response(motors[motor_id], payload)
        if payload[0] == 0xA1 and args.drop_torque_ack == motor_id:
            continue
        if reply is not None:
            bus.send(CAN_FRAME.pack(CAN_BASE + motor_id, 8, reply))

    bus.close()


if __name__ == "__main__":
    main()
