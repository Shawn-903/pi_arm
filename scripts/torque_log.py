#!/usr/bin/env python3
"""Record Pi Arm hardware snapshots without acquiring control. Analyze CSV without ROS."""
import argparse
import csv
import math
from pathlib import Path
import statistics
import time


JOINTS = ('joint_01', 'joint_02', 'joint_04', 'joint_05', 'joint_06', 'joint_09')
IDS = range(1, 7)
FIELDS = ['stamp_ns', 'elapsed_s', 'gap_ms', 'quality', 'interface', 'calibration',
          'torque_active', 'amps_per_count', 'j2_radius_mm', 'j2_delta_n']
for axis in IDS:
    FIELDS.extend([f'j{axis}_deg', f'j{axis}_dps'])
    FIELDS.extend(f'can{axis}_{key}' for key in (
        'encoder_deg', 'age_ms', 'enabled', 'iq_raw', 'iq_a', 'nm_per_amp', 'estimated_nm'))


def snapshot(msg):
    if set(msg.motor_ids) != set(IDS) or set(msg.joint_names) != set(JOINTS):
        raise ValueError('轴标识不完整')
    vectors = (msg.motor_ids, msg.joint_names, msg.positions, msg.velocities, msg.motor_fresh,
               msg.motor_errors, msg.motor_error_codes, msg.motor_enabled, msg.motor_ages_sec,
               msg.raw_protocol_positions_deg, msg.motor_nm_per_amp, msg.motor_iq_raw,
               msg.fresh, msg.errors, msg.error_codes)
    if any(len(v) != 6 for v in vectors):
        raise ValueError('缺少六轴反馈，请核对力矩接口和运行模式')
    scale = msg.motor_amps_per_count
    radius = msg.cable_drum_radii_mm[1]
    if not all(math.isfinite(x) and x > 0 for x in (scale, radius, *msg.motor_nm_per_amp)):
        raise ValueError('缺少有效的电流、力矩或卷筒参数')
    issues = []
    if not msg.connected:
        issues.append('offline')
    if not msg.calibrated or not msg.kinematics_valid:
        issues.append('kinematics')
    if not all(msg.fresh) or not all(msg.motor_fresh):
        issues.append('stale')
    if any(msg.errors) or any(msg.motor_errors) or any(msg.error_codes) or any(msg.motor_error_codes):
        issues.append('fault')
    if not all(msg.motor_enabled):
        issues.append('disabled')
    row = dict(interface=msg.can_interface, calibration=msg.calibration_id,
               torque_active=int(msg.torque_active), amps_per_count=scale, j2_radius_mm=radius)
    for axis, name in enumerate(JOINTS, 1):
        j = msg.joint_names.index(name)
        row[f'j{axis}_deg'] = math.degrees(msg.positions[j])
        row[f'j{axis}_dps'] = math.degrees(msg.velocities[j])
        i = msg.motor_ids.index(axis)
        key = f'can{axis}_'
        raw = msg.motor_iq_raw[i]
        if abs(raw) > 2048 or msg.motor_ages_sec[i] < 0:
            issues.append(f'range{axis}')
        row[key + 'age_ms'] = msg.motor_ages_sec[i] * 1000
        row[key + 'enabled'] = int(msg.motor_enabled[i])
        row[key + 'encoder_deg'] = msg.raw_protocol_positions_deg[i]
        row[key + 'iq_raw'] = raw
        row[key + 'iq_a'] = raw * scale
        row[key + 'nm_per_amp'] = msg.motor_nm_per_amp[i]
        row[key + 'estimated_nm'] = raw * scale * msg.motor_nm_per_amp[i]
    if any(isinstance(x, float) and not math.isfinite(x) for x in row.values()):
        issues.append('nonfinite')
    row['quality'] = '|'.join(issues) or 'ok'
    row['j2_delta_n'] = '' if issues else abs(row['can2_estimated_nm']) * 1000 / radius
    return row


class Recorder:
    def __init__(self, stream):
        self.writer = csv.DictWriter(stream, FIELDS)
        self.writer.writeheader()
        self.first = self.last = None
        self.count = self.valid = self.duplicates = 0

    def add(self, msg):
        stamp = msg.stamp.sec * 10**9 + msg.stamp.nanosec
        if stamp <= 0:
            return
        if stamp == self.last:
            self.duplicates += 1
            return
        if self.last is not None and stamp < self.last:
            raise ValueError('硬件时钟回退，请分段记录')
        row = snapshot(msg)
        if self.first is None:
            self.first = stamp
        row.update(stamp_ns=stamp, elapsed_s=(stamp - self.first) / 1e9,
                   gap_ms=(stamp - self.last) / 1e6 if self.last else '')
        self.writer.writerow(row)
        self.last = stamp
        self.count += 1
        self.valid += row['quality'] == 'ok'


def record(path, duration, topic):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from pi_arm_interfaces.msg import HardwareState

    if not hasattr(HardwareState, 'motor_iq_raw'):
        raise ValueError('当前 ROS 接口缺少 motor_iq_raw，请加载 V0.71 工作区')
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('pi_arm_torque_log', enable_rosout=False,
                             start_parameter_services=False)
    try:
        with path.open('x', encoding='utf-8', newline='') as stream:
            log = Recorder(stream)
            node.create_subscription(HardwareState, topic, log.add, qos_profile_sensor_data)
            start = last_seen = report = time.monotonic()
            print(f'订阅 {topic} → {path}，Ctrl+C 结束', flush=True)
            try:
                while rclpy.ok():
                    previous = log.count
                    rclpy.spin_once(node, timeout_sec=0.1)
                    now = time.monotonic()
                    if log.count != previous:
                        last_seen = now
                        if previous == 0:
                            start = now
                    if now - last_seen > 5:
                        raise ValueError('5 秒未收到新的硬件时间戳，请检查域、话题和控制服务')
                    if now - report >= 1:
                        stream.flush()
                        print(f'已记 {log.count} 帧，有效 {log.valid}，重复 {log.duplicates}', flush=True)
                        report = now
                    if log.count and duration and now - start >= duration:
                        break
            except KeyboardInterrupt:
                pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


def analyze(path, start=0, end=math.inf):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != FIELDS:
            raise ValueError('CSV 表头不匹配')
        rows = [r for r in reader if start <= float(r['elapsed_s']) <= end]
    if not rows:
        raise ValueError('所选区间没有数据')
    valid = [r for r in rows if r['quality'] == 'ok']
    print(f'区间 {rows[0]["elapsed_s"]}–{rows[-1]["elapsed_s"]} s，有效 {len(valid)}/{len(rows)}')
    if len(rows) > 1:
        gaps = [float(r['gap_ms']) for r in rows[1:]]
        threshold = statistics.median(gaps) * 1.5
        print(f'平均 {1000/statistics.mean(gaps):.2f} Hz，最大间隔 {max(gaps):.2f} ms，'
              f'超过中位间隔 1.5 倍 {sum(g > threshold for g in gaps)} 次')
    if not valid:
        raise ValueError('没有可分析的有效帧，检查 quality 列，原始数据已保留')
    print('CAN   Iq均值(A)   力矩均值   标准差   带符号绝对峰值(N·m)   峰值时刻(s)')
    for axis in IDS:
        iq = [float(r[f'can{axis}_iq_a']) for r in valid]
        torque = [float(r[f'can{axis}_estimated_nm']) for r in valid]
        peak = max(range(len(torque)), key=lambda i: abs(torque[i]))
        print(f'{axis:3} {statistics.mean(iq):10.4f} {statistics.mean(torque):10.4f} '
              f'{statistics.pstdev(torque):9.4f} {torque[peak]:15.4f} '
              f'{float(valid[peak]["elapsed_s"]):15.4f}')
    delta = max(float(r['j2_delta_n']) for r in valid)
    print(f'CAN2 卷筒等效张力差采样峰值 {delta:.2f} N（理想估计，非单侧张力）')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(required=True, dest='command')
    capture = commands.add_parser('record')
    capture.add_argument('file', type=Path)
    capture.add_argument('--seconds', type=float, default=0, help='从首帧起计，0 表示手动结束')
    capture.add_argument('--topic', default='/pi_arm/hardware_state')
    summary = commands.add_parser('analyze')
    summary.add_argument('file', type=Path)
    summary.add_argument('--start', type=float, default=0)
    summary.add_argument('--end', type=float, default=math.inf)
    args = parser.parse_args()
    try:
        if args.command == 'record':
            if not math.isfinite(args.seconds) or args.seconds < 0:
                parser.error('时长应为非负有限数')
            record(args.file, args.seconds, args.topic)
            analyze(args.file)
        else:
            if not 0 <= args.start < args.end:
                parser.error('需要 0 ≤ start < end')
            analyze(args.file, args.start, args.end)
    except (OSError, ValueError, TypeError, ImportError, csv.Error) as error:
        parser.exit(1, f'{error}\n')


if __name__ == '__main__':
    main()
