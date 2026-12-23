"""Native ros2_control tests. Requires isolated normal vcan0 with zero-angle calibration."""
import argparse
import json
import os
import socket
import struct
import subprocess
import time

import rclpy
from controller_manager_msgs.srv import SwitchController
from rclpy.qos import qos_profile_sensor_data
from pi_arm_interfaces.msg import HardwareState, JointEffort
from pi_arm_interfaces.srv import ManageMotor, SetMotionArmed, TorqueControl


def check(deflection):
    if not __debug__ or os.getenv("ROS_DOMAIN_ID") != "85" or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        raise RuntimeError("requires isolated test domain 85, localhost discovery and assertions")
    link = json.loads(subprocess.check_output(["ip", "-j", "-d", "link", "show", "vcan0"]))[0]
    if link["linkinfo"]["info_kind"] != "vcan":
        raise RuntimeError("requires virtual CAN")
    rclpy.init()
    node = rclpy.create_node("pi_arm_effort_vcan_test")
    samples = []
    node.create_subscription(HardwareState, "/pi_arm/hardware_state", samples.append, qos_profile_sensor_data)
    pub = node.create_publisher(JointEffort, "/joint_effort_controller/commands", 1)
    torque = node.create_client(TorqueControl, "/pi_arm/hardware/torque")
    enable = node.create_client(ManageMotor, "/pi_arm/hardware/enable_motor")
    position = node.create_client(SetMotionArmed, "/pi_arm/hardware/set_motion_armed")

    def until(predicate, timeout=3):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)
            if samples and predicate(samples[-1]):
                return samples[-1]
        raise AssertionError((len(samples), samples[-1].torque_status if samples else "no feedback"))

    def virtual():
        assert node.count_publishers("/pi_arm/hardware_state") == 1
        assert samples and samples[-1].can_interface == "vcan0" and not samples[-1].commissioning

    def call(client, request, expected=True):
        virtual()
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=2)
        result = future.result()
        assert result and result.success == expected, result
        return result

    def switch_effort(activate):
        virtual()
        client = node.create_client(SwitchController, "/controller_manager/switch_controller")
        assert client.wait_for_service(timeout_sec=2)
        req = SwitchController.Request(strictness=SwitchController.Request.STRICT)
        req.timeout.sec = 1
        controllers = ["joint_effort_controller"]
        if activate:
            req.activate_controllers = controllers
        else:
            req.deactivate_controllers = controllers
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=2)
        assert future.result() and future.result().ok, future.result()
        node.destroy_client(client)

    def start():
        until(lambda s: s.control_permitted and s.motor_test_permitted)
        return call(torque, TorqueControl.Request(operation="start", owner="ros-vcan")).session_id

    def send(token, sequence, target, delay_ns=0):
        virtual()
        now = node.get_clock().now()
        stamp = (now - rclpy.duration.Duration(nanoseconds=delay_ns)).to_msg()
        pub.publish(JointEffort(session_id=token, sequence=sequence, stamp=stamp, effort_nm=target))

    def stopped(token):
        s = until(lambda h: h.torque_session_id == token and not h.torque_active and
                  not h.motion_stop_pending and not any(h.motor_iq_raw))
        assert not s.motion_stop_failed
        return s

    current = 0
    try:
        for client in (torque, enable, position):
            assert client.wait_for_service(timeout_sec=5)
        until(lambda s: all(s.motor_fresh) and pub.get_subscription_count() == 1)
        if not all(samples[-1].motor_enabled):
            call(enable, ManageMotor.Request(motor_id=0))
        current = start()
        if deflection:
            # One command only. A four-degree change crosses a quantization threshold
            # in the wrist Jacobian without another DDS message or browser heartbeat.
            with socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
                bus.bind(("vcan0",))
                bus.settimeout(.5)
                send(current, 1, [0., 0., 0., 1.0014, 0., 0.])
                raw = []
                end = time.monotonic() + .8
                while time.monotonic() < end:
                    cid, _, data = struct.unpack("=IB3x8s", bus.recv(16))
                    if cid == 0x145 and data[:2] == bytes([0xa1, 0]):
                        raw.append(struct.unpack_from("<h", data, 4)[0])
                    if cid == 0x145 and data[0] == 0x81:
                        break
                assert raw[0] == -61 and raw[-1] == -62, raw
                s = stopped(current)
                assert s.torque_sequence == 1 and s.torque_cycles > 8
                print("PASS single DDS command, cycles", s.torque_cycles, "CAN5", raw)
            return

        a = [1., 2., 3., 1., 1., 1.]
        b = [-v for v in a]
        raw = [-8, -20, 18, 61, -61, -64]
        send(current, 2, a)
        s = until(lambda h: h.torque_streaming and list(h.motor_iq_raw) == raw)
        assert not s.axis_test_active and not s.control_permitted
        call(position, SetMotionArmed.Request(armed=True, lease_id=831), False)
        send(current, 3, b)
        s = until(lambda h: h.torque_sequence == 3 and list(h.motor_iq_raw) == [-x for x in raw])
        for _ in range(6):
            send(current, 2, a)
            time.sleep(.025)
            send(current, 3, a)
            send(current, 4, a, 900000000)
            time.sleep(.025)
        s = stopped(current)
        assert s.torque_sequence == 3 and s.torque_cycles > 8, s.torque_sequence
        print("PASS live target changes, expiry despite duplicate/older/stale samples, cycles", s.torque_cycles)
        previous = current
        until(lambda h: h.control_permitted)
        call(position, SetMotionArmed.Request(armed=True, lease_id=832))
        call(torque, TorqueControl.Request(operation="start", owner="ros-vcan"), False)
        call(position, SetMotionArmed.Request(armed=False, lease_id=832))
        current = start()
        send(previous, 12, b)
        s = until(lambda h: h.torque_session_id == current)
        assert s.torque_sequence == 0 and not s.torque_streaming
        send(current, 1, a)
        until(lambda h: h.torque_streaming)
        send(current, 2, [0.]*6)
        stopped(current)
        print("PASS mutual exclusion, old session rejected, zero vector releases")
        for invalid in ([1000.]*6, [float("nan")]+a[1:]):
            current = start()
            send(current, 1, invalid)
            s = stopped(current)
            assert s.torque_cycles == 0 and s.torque_sequence == 1, s.torque_status
        print("PASS out-of-range and nonfinite input rejected before output")
        current = start()
        send(current, 1, a)
        until(lambda h: h.torque_streaming)
        switch_effort(False)
        try:
            s = stopped(current)
            assert "控制器已停用" in s.torque_status, s.torque_status
        finally:
            switch_effort(True)
        current = start()
        send(current, 1, b)
        until(lambda h: h.torque_streaming and list(h.motor_iq_raw) == [-x for x in raw])
        print("PASS effort controller deactivation releases, reactivation accepts fresh target")
        # Keep changing the six-vector beyond the 400 ms input lease without
        # browser heartbeats. Depth one allows intermediate samples to be dropped.
        begin = time.monotonic()
        for seq in range(2, 102):
            send(current, seq, [v * (seq / 101.) for v in a])
            deadline = begin + (seq - 1) * .02
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=max(0., deadline - time.monotonic()))
            assert samples[-1].torque_active and samples[-1].torque_session_id == current
        s = until(lambda h: h.torque_sequence == 101 and list(h.motor_iq_raw) == raw)
        assert s.torque_cycles >= 80, s.torque_cycles
        call(torque, TorqueControl.Request(operation="stop", session_id=current))
        stopped(current)
        print("PASS 100 changing targets over 2 s, observed local cycles", s.torque_cycles)
    finally:
        if current and samples and samples[-1].torque_active:
            call(torque, TorqueControl.Request(operation="stop", session_id=current))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--deflection", action="store_true", help="emulator --effort-deflection")
    check(parser.parse_args().deflection)
