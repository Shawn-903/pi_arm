"""Exercise CSV capture and analysis without ROS or a motor connection."""
import contextlib
import csv
import io
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

import torque_log as log


def frame():
    return SimpleNamespace(
        stamp=SimpleNamespace(sec=1700000000, nanosec=0),
        can_interface="vcan0", calibration_id="test", torque_active=False,
        joint_names=list(reversed(log.JOINTS)), motor_ids=[2, 1, 3, 5, 4, 6],
        positions=[math.radians(i) for i in range(6)], velocities=[0.1] * 6,
        raw_protocol_positions_deg=[10.] * 6, motor_ages_sec=[0.01] * 6,
        connected=True, calibrated=True, kinematics_valid=True,
        errors=[False] * 6, motor_errors=[False] * 6,
        error_codes=[0] * 6, motor_error_codes=[0] * 6,
        fresh=[True] * 6, motor_fresh=[True] * 6, motor_enabled=[True] * 6,
        motor_iq_raw=[-10, 1, 2, 3, 4, 5], motor_amps_per_count=0.01,
        motor_nm_per_amp=[6.3] * 3 + [0.96] * 3,
        cable_drum_radii_mm=[16.25] * 7)


class TorqueLogTest(unittest.TestCase):
    def test_mapping_and_units(self):
        row = log.snapshot(frame())
        self.assertAlmostEqual(row['j2_deg'], 4)
        self.assertAlmostEqual(row['j2_dps'], math.degrees(0.1))
        self.assertEqual(row['can5_iq_raw'], 3)
        self.assertAlmostEqual(row['can2_estimated_nm'], -0.63)
        self.assertAlmostEqual(row['j2_delta_n'], 630 / 16.25)

    def test_bad_data(self):
        msg = frame()
        msg.motor_fresh[1] = False
        msg.velocities[1] = math.nan
        row = log.snapshot(msg)
        self.assertEqual(row['quality'], 'stale|nonfinite')
        self.assertEqual(row['j2_delta_n'], '')
        msg.motor_iq_raw = []
        with self.assertRaises(ValueError):
            log.snapshot(msg)

    def test_timing_and_analysis(self):
        msg = frame()
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'test.csv'
            with path.open('w', newline='') as stream:
                rec = log.Recorder(stream)
                rec.add(msg)
                rec.add(msg)
                msg.stamp.nanosec = 10000000
                msg.motor_enabled[0] = False
                msg.motor_iq_raw[0] = 500
                rec.add(msg)
                msg.stamp.nanosec = 1
                with self.assertRaises(ValueError):
                    rec.add(msg)
            self.assertEqual((rec.count, rec.duplicates, rec.valid), (2, 1, 1))
            with path.open() as stream:
                self.assertEqual(list(csv.DictReader(stream))[1]['gap_ms'], '10.0')
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                log.analyze(path)
                with self.assertRaises(ValueError):
                    log.analyze(path, start=0.01)
            self.assertIn('100.00 Hz', output.getvalue())
            self.assertIn('38.77 N', output.getvalue())


if __name__ == '__main__':
    unittest.main()
