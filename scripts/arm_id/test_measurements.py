"""Known offsets and counterexamples for settled-current and tracker comparisons."""

from copy import deepcopy
import unittest

import numpy as np

from . import accuracy, holding
from .model import Model
from .test_arm_id import fixture


def wrist_holds(model, later=False):
    data = fixture(model)
    angles = [0, 25, 50, 25, 0, -25, -50, -25, 0]
    if later:
        angles = [0, -50, 0, 50, 15, 0]
    data["steps"] = data["steps"][:len(angles)-1]
    data["points"] = data["points"][:len(angles)]
    for n, p in enumerate(data["points"]):
        q = np.eye(6)[3]*angles[n]
        p["target_deg"] = p["j_deg"] = q
        phi = model.transmission(np.deg2rad(q))[0]
        p["can_encoder_deg"] = 23+np.rad2deg(phi)*model.ratios*model.D
        sign = np.sign(angles[n]-angles[n-1]) if n else 0.
        raw = 20*sign*np.arange(6)+10*np.sin(np.deg2rad(q[3]))
        if later:
            raw[1] += 30
            for k in ("start_ns", "end_ns"):
                p[k] += 100_000_000_000
        p["can_iq_raw"] = raw
        p["can_estimated_nm"] = raw*data["nm_per_amp"]*data["amps_per_count"]
    return data


def paired_fixture():
    train = [[0, 0, 0, 0, 0, 0]]
    test = [[0, i*5, 0, 0, 0, 0] for i in range(1, 9)]
    data = dict(source="synthetic", setup="J1_detached", frame="base_link",
                calibration="fixture", registration="fixed", frozen_model="example",
                marker_tool0_mm=[0, 0, 33.5], train_deg=train, test_deg=test, poses=[])
    for i, q in enumerate(test):
        pose = dict(target_deg=q, target_base_mm=[i, 20, 30], pairs=[])
        for sign in (-1, 1):
            for n in (-1, 0, 1):
                uid = f"{i}/{sign}/{n}/"
                before = dict(reading_id=uid+"a", marker_base_mm=[i+3, 20+2*sign, 30+.1*n])
                after = dict(reading_id=uid+"b", marker_base_mm=[i+.5, 20+.5*sign, 30+.1*n])
                pose["pairs"].append(dict(approach_from_deg=[0, q[1]-5*sign, 0, 0, 0, 0],
                                          corrected_deg=[0, q[1]-.2, 0, 0, 0, 0],
                                          before=before, after=after))
        data["poses"].append(pose)
    return data


class Holding(unittest.TestCase):
    def setUp(self):
        self.model = Model()
        self.train = wrist_holds(self.model)
        self.test = wrist_holds(self.model, True)

    def test_adjacent_holds_and_frozen_fit(self):
        r = holding.evaluate(self.model, self.train, self.test, 4)
        self.assertEqual(r["active_can"], [5])
        self.assertEqual(len(r["train_pairs"]), 3)
        pair, = r["test_pairs"]
        self.assertEqual(pair["increasing_steps"], [2])
        self.assertEqual(pair["decreasing_steps"], [5])
        self.assertAlmostEqual(pair["midpoint_Nm"][2], 0.)
        nominal = self.model.project(np.zeros(6), np.arange(6)*20*33/2048*self.test["nm_per_amp"])
        np.testing.assert_allclose(pair["half_difference_Nm"], nominal[1:])
        self.assertEqual(r["one_step_targets"], [2, 3, 4, 5])
        self.assertTrue(r["later_session"] and r["same_background"])
        scores = r["models"]["interaction"]["one_step"]
        self.assertAlmostEqual(scores["frozen"]["current_A"]["rmse"][0], 30*33/2048)
        self.assertGreater(scores["passive_previous"]["combined_rmse_Nm"], .1)
        self.assertLess(scores["passive_residual"]["combined_rmse_Nm"], 1e-9)
        self.test["points"][2]["window"] = {"quality": "holding_activity"}
        self.test["segments"] = [{"first": 4}]
        self.assertEqual(holding.evaluate(self.model, self.train, self.test, 4)["one_step_targets"], [5])

    def test_causality(self):
        y = np.arange(20.).reshape(4, 5)
        args = np.zeros_like(y), np.array([1, 2, 3]), np.array([False]*3+[True, False])
        prev = holding._one_step(y, *args)
        y[2:] += 10
        changed = holding._one_step(y, *args)
        for name, x in prev.items():
            np.testing.assert_array_equal(changed[name][:2], x[:2])
        delta = changed["passive_residual"][-1]-prev["passive_residual"][-1]
        np.testing.assert_array_equal(delta, [10, 10, 10, 0, 10])

    def test_invalid_session(self):
        for bad in (self.train, {**self.test, "calibration": "changed"},
                    {**self.test, "setup": "J1_restored"}):
            with self.assertRaises(ValueError):
                holding.evaluate(self.model, self.train, bad, 4)


class Accuracy(unittest.TestCase):
    def setUp(self):
        self.model = Model()
        self.data = paired_fixture()

    def test_independent_metrics(self):
        r = accuracy.evaluate(self.model, self.data)
        self.assertEqual(r["readings_per_case"], 48)
        self.assertTrue(all(r["criteria"].values()))
        self.assertFalse(r["measured_criteria_met"])
        self.assertAlmostEqual(r["before"]["centroid"]["rms_mm"], 3)
        self.assertAlmostEqual(r["before"]["approach_separation"]["rms_mm"], 4)
        for group in (r["before"], r["after"]):
            self.assertAlmostEqual(group["within_direction"]["rms_mm"]**2, .02/3)
            self.assertAlmostEqual(group["position"]["rms_mm"]**2,
                                   group["centroid"]["rms_mm"]**2 +
                                   .25*group["approach_separation"]["rms_mm"]**2 +
                                   group["within_direction"]["rms_mm"]**2)

    def test_lower_rms_can_hide_worse_reversal(self):
        for p in self.data["poses"]:
            for pair in p["pairs"]:
                y = pair["after"]["marker_base_mm"][1]
                pair["after"]["marker_base_mm"][1] = 20+5*(y-20)
        r = accuracy.evaluate(self.model, self.data)
        self.assertTrue(r["criteria"]["rms_down_20pct"])
        self.assertFalse(r["criteria"]["separation_not_higher"])

    def test_small_experiment_and_zero_baseline(self):
        self.data["test_deg"].pop()
        self.data["poses"].pop()
        for pose in self.data["poses"]:
            pose["pairs"] = [pose["pairs"][i] for i in (0, 1, 3, 4)]
            for p in pose["pairs"]:
                p["before"]["marker_base_mm"] = pose["target_base_mm"]
        r = accuracy.evaluate(self.model, self.data)
        self.assertIsNone(r["rms_reduction_pct"])
        self.assertFalse(any(r["criteria"].values()))

    def test_missing_reused_or_changed_data(self):
        for field, value in (("source", "controller"), ("poses", self.data["poses"][:-1]),
                             ("train_deg", self.data["test_deg"]), ("registration", "")):
            with self.assertRaises(ValueError):
                accuracy.evaluate(self.model, {**self.data, field: value})
        for error in ("duplicate", "incomplete", "approach", "nonfinite", "detached"):
            case = deepcopy(self.data)
            pairs = case["poses"][0]["pairs"]
            if error == "duplicate":
                pairs[0]["after"]["reading_id"] = " "+pairs[1]["before"]["reading_id"]
            elif error == "incomplete":
                pairs.pop()
            elif error == "approach":
                pairs[0]["corrected_deg"][1] = 15
            elif error == "nonfinite":
                pairs[0]["before"]["marker_base_mm"][0] = np.nan
            else:
                pairs[0]["corrected_deg"][0] = .1
            with self.assertRaises(ValueError):
                accuracy.evaluate(self.model, case)
